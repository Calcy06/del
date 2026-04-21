#include <stdio.h>      // 标准输入输出库，用于printf等
#include <stdlib.h>     // 标准库，内存分配、程序退出等
#include <string.h>     // 字符串操作库，memcpy、memset等
#include <unistd.h>     // Unix标准库，sleep、close等系统调用
#include <modbus.h>     // libmodbus核心头文件
#include <modbus-rtu.h> // Modbus RTU模式专用接口
#include <libubox/uloop.h> // OpenWrt通用事件循环库（定时器、事件）
#include <errno.h>      // 错误码定义，用于获取系统错误号

// 日志打印宏
// 作用：带颜色、函数名、行号的格式化打印，方便调试
// %s: 函数名 __FUNCTION__
// %d: 行号 __LINE__
// format...: 可变参数，类似printf
#define LOG(format, argument...) printf("\033[1;32m[ %s ](line %d) -> " format "\r\n\033[0m", __FUNCTION__, __LINE__, ##argument)

// Modbus串口结构体
// 作用：统一管理一个Modbus RTU设备的所有配置与上下文
typedef struct modbus_serial_s {
    char name[10];          // 串口设备名，如ttyS1、ttyUSB0
    int serial_type;        // 串口类型：1=RS232，其他=RS485
    int speed;              // 波特率：9600、115200等
    int data_bits;          // 数据位：通常8
    int stop_bits;          // 停止位：1或2
    char check_bits[2];     // 校验位：N无/E偶/O奇
    modbus_t *ctx;          // libmodbus上下文句柄，所有操作都靠它
} modbus_serial_t;

// 倾角传感器数据结构体
// 作用：存储解析后的X/Y/Z三轴角度值
typedef struct InclinationSensor_s {
    float angle_x;  // X轴倾角（单位：度）
    float angle_y;  // Y轴倾角
    float angle_z;  // Z轴倾角
} InclinationSensor_t;

// 全局变量：Modbus RTU控制句柄
modbus_serial_t rtuctl;
// 全局变量：倾角传感器数据
InclinationSensor_t incsensor;
// 全局定时器：用于周期性读取传感器
static struct uloop_timeout g_rtu_timer;

/**
 * 函数功能：将传感器的2字节原始值转为实际角度
 * 传入参数：
 *   uint16_t input：从寄存器读到的16位无符号数
 * 返回值：
 *   float：转换后的角度（带符号，除以100）
 * 说明：
 *   传感器把角度放大100倍存储，如 -0.03° 存为 0xfffd
 */
float convert_to_signed_float(uint16_t input) {
    // 把无符号16位强转成有符号16位，处理负数
    int16_t signed_value = (int16_t)input;
    // 除以100得到真实角度
    float final_value = signed_value / 100.0f;
    return final_value;
}

/**
 * 函数功能：Modbus定时轮询回调函数（uloop定时器触发）
 * 传入参数：
 *   struct uloop_timeout *uloop_t：定时器结构体
 * 作用：
 *   每隔1秒读取一次倾角传感器三轴寄存器并解析
 */
static void modbus_rtu_timed_polling(struct uloop_timeout *uloop_t) {
    int regs = 0;                // 实际读到的寄存器个数
    int i = 0;                   // 循环变量
    uint16_t buf[50] = {0};      // 数据接收缓冲区

    // 读取倾角传感器寄存器
    // 从站地址已提前设置为1
    // 参数：ctx, 起始寄存器地址0x01, 读取数量0x03, 接收buf
    // 对应指令：01 03 00 01 00 03 54 0B
    regs = modbus_read_registers(rtuctl.ctx, 0x01, 0x03, buf);

    // 返回-1表示读取失败
    if (regs == -1) {
        LOG("%s\n", modbus_strerror(errno));
        goto end; // 直接去重启定时器
    }

    LOG("regs %d \n", regs); // 打印读到的寄存器数量（正常应为3）

    // 把3个寄存器分别转为X/Y/Z角度
    incsensor.angle_x = convert_to_signed_float(buf[0]);
    incsensor.angle_y = convert_to_signed_float(buf[1]);
    incsensor.angle_z = convert_to_signed_float(buf[2]);

    // 打印角度，保留两位小数
    LOG("<%.2f°> \n", incsensor.angle_x);
    LOG("<%.2f°> \n", incsensor.angle_y);
    LOG("<%.2f°> \n", incsensor.angle_z);

end:
    // 重新设置定时器回调
    uloop_t->cb = modbus_rtu_timed_polling;
    // 1000ms后再次触发
    uloop_timeout_set(uloop_t, 1000);
}

/**
 * 函数功能：初始化并打开Modbus RTU串口
 * 传入参数：
 *   modbus_serial_t *node：串口配置结构体（波特率、设备名等）
 * 返回值：
 *   0成功，-1失败
 */
static int modbus_serial_registers(modbus_serial_t *node) {
    int i = 0;
    char port_name[32]; // 存放完整设备路径 /dev/ttyS1

    LOG("************** modbus_serial_registers start\n");
    LOG("name:%s \n", node->name);
    LOG("serial_type:%d \n", node->serial_type);
    LOG("speed:%d \n", node->speed);
    LOG("data_bits:%d \n", node->data_bits);
    LOG("stop_bits:%d \n", node->stop_bits);
    LOG("check_bits:%s \n", node->check_bits);

    memset(port_name, 0, 32);

    // 拼接设备路径 /dev/xxx
    if (node->name != NULL) {
        sprintf(port_name, "/dev/%s", node->name);
        LOG("name:%s \n", port_name);
    } else {
        LOG("name:%s disenale open\n", port_name);
        return -1;
    }

    // 创建Modbus RTU上下文
    // 参数：设备名、波特率、校验位、数据位、停止位
    node->ctx = modbus_new_rtu(port_name,
                               node->speed,
                               (char)node->check_bits[0],
                               node->data_bits,
                               node->stop_bits);

    // 创建失败
    if (node->ctx == NULL) {
        LOG("Connexion failed: %s\n", modbus_strerror(errno));
        return -1;
    }

    // 开启libmodbus调试模式，会打印原始收发数据
    modbus_set_debug(node->ctx, TRUE);

    // 设置从机地址为 1（对应传感器地址01）
    modbus_set_slave(node->ctx, 1);

    // 设置串口模式 RS232 / RS485
    if (node->serial_type == 1) {
        modbus_rtu_set_serial_mode(node->ctx, MODBUS_RTU_RS232);
    } else {
        modbus_rtu_set_serial_mode(node->ctx, MODBUS_RTU_RS485);
    }

    // 设置RS485方向控制脚（RTS）发送时拉高
    modbus_rtu_set_rts(node->ctx, MODBUS_RTU_RTS_UP);

    // 打开串口设备
    if (modbus_connect(node->ctx) == -1) {
        LOG("Connexion failed: %s\n", modbus_strerror(errno));
        modbus_free(node->ctx); // 释放上下文
        return -1;
    }

    // 设置超时：3秒无回复则判定失败
    modbus_set_response_timeout(node->ctx, 3, 0);

    LOG("************** modbus_serial_registers end\n");
    return 0;
}

int main(int argc, char *argv[]) {
    // 配置串口：设备名 ttyS1
    memcpy(rtuctl.name, "ttyS1", 11);
    // 无校验 N
    memcpy(rtuctl.check_bits, "N", 11);
    // RS485
    rtuctl.serial_type = 2;
    // 波特率9600
    rtuctl.speed = 9600;
    // 数据位8
    rtuctl.data_bits = 8;
    // 停止位1（这里写0实际库内部会默认1，不影响）
    rtuctl.stop_bits = 0;

    // 初始化Modbus RTU
    modbus_serial_registers(&rtuctl);

    // 启动第一次定时器
    modbus_rtu_timed_polling(&g_rtu_timer);

    // 进入事件循环（阻塞，等待定时器触发）
    uloop_run();

    // 退出事件循环
    uloop_done();

    return 0;
}