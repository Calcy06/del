// 标准输入输出头文件（printf/scanf 等）
#include <stdio.h>
// Unix 标准接口头文件（open/read/write/close 等系统调用）
#include <unistd.h>
// 标准库头文件（atoi/exit 等）
#include <stdlib.h>
// 字符串处理头文件（strcpy/strlen 等）
#include <string.h>
// 文件控制头文件（open 函数的标志位定义，如 O_RDWR）
#include <fcntl.h>
// 字符处理头文件（本案例未使用）
#include <ctype.h>
// 时间相关头文件（本案例未使用）
#include <time.h>
// 错误码处理头文件（perror/errno 等）
#include <errno.h>
// 串口配置核心头文件（termios 结构体、串口参数设置函数）
#include <termios.h>
// libubox 事件循环头文件（uloop_fd/uloop_timeout 事件管理）
#include <libubox/uloop.h>

// 串口文件描述符事件句柄，用于注册串口读事件到 uloop
struct uloop_fd g_com_dev;
// 定时器事件句柄，用于注册定时发送任务到 uloop
struct uloop_timeout g_time_send;

/* 存储用户输入的串口号，比如 "/dev/ttyS0" */
char serial[50] = {0};
/* 存储用户输入的波特率，比如 9600 */
uint32_t bound = 0;

/**
 * @brief 设置串口校验位
 * @param opt 串口配置结构体指针
 * @param parity 校验位类型：'N'无校验/'E'偶校验/'O'奇校验
 */
static void set_parity(struct termios *opt, char parity)
{
    switch (parity)
    {
        case 'N': /* 无校验模式 */
            opt->c_cflag &= ~PARENB; // 清除 PARENB 位，关闭校验
            break;
        case 'E': /* 偶校验模式 */
            opt->c_cflag |= PARENB;  // 开启校验
            opt->c_cflag &= ~PARODD; // 选择偶校验（清除 PARODD 位）
            break;
        case 'O': /* 奇校验模式 */
            opt->c_cflag |= PARENB;  // 开启校验
            opt->c_cflag |= PARODD;  // 选择奇校验（设置 PARODD 位）
            break;
        default: /* 默认无校验 */
            opt->c_cflag &= ~PARENB;
            break;
    }
}

/**
 * @brief 设置串口数据位
 * @param opt 串口配置结构体指针
 * @param databit 数据位长度：5/6/7/8
 */
static void set_data_bit(struct termios *opt, unsigned int databit)
{
    opt->c_cflag &= ~CSIZE; // 先清除所有数据位配置位
    switch (databit)
    {
        case 8:
            opt->c_cflag |= CS8; // 设置为 8 位数据位
            break;
        case 7:
            opt->c_cflag |= CS7; // 设置为 7 位数据位
            break;
        case 6:
            opt->c_cflag |= CS6; // 设置为 6 位数据位
            break;
        case 5:
            opt->c_cflag |= CS5; // 设置为 5 位数据位
            break;
        default:
            opt->c_cflag |= CS8; // 默认 8 位数据位
            break;
    }
}

/**
 * @brief 将用户输入的波特率转换为 termios 可识别的波特率宏
 * @param baudrate 用户输入的波特率数值（如 9600）
 * @return 对应的波特率宏（如 B9600），不支持的波特率返回 0
 */
static uint32_t com_set_speed(uint32_t baudrate)
{
    uint32_t speed;
    switch (baudrate)
    {
        case 300:
            speed = B300;
            break;
        case 1200:
            speed = B1200;
            break;
        case 2400:
            speed = B2400;
            break;
        case 4800:
            speed = B4800;
            break;
        case 9600:
            speed = B9600;
            break;
        case 19200:
            speed = B19200;
            break;
        case 38400:
            speed = B38400;
            break;
        case 115200:
            speed = B115200;
            break;
        case 460800:
            speed = B460800;
            break;
        default:
            speed = 0; // 不支持的波特率返回 0
            break;
    }
    return speed;
}

/**
 * @brief 设置串口停止位
 * @param opt 串口配置结构体指针
 * @param stopbit 停止位数量：1/2
 */
static void set_stopbit(struct termios *opt, const char stopbit)
{
    if (1 == stopbit)
    {
        opt->c_cflag &= ~CSTOPB; /* 1 个停止位：清除 CSTOPB 位 */
    }
    else if (2 == stopbit)
    {
        opt->c_cflag |= CSTOPB; /* 2 个停止位：设置 CSTOPB 位 */
    }
    else
    {
        opt->c_cflag &= ~CSTOPB; /* 默认 1 个停止位 */
    }
}

/**
 * @brief 串口设备初始化函数：打开串口并配置所有参数
 * @return 成功返回串口文件描述符，失败返回 -1
 */
int com_dev_init()
{
    struct termios opt; // 串口配置结构体
    int fd;             // 串口文件描述符
    uint32_t speed;     // termios 波特率宏

    // 1. 打开串口设备
    fd = open(serial, O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd < 0)
    {
        printf("Error: open() %s failed\n", serial);
        return -1;
    }

    // 2. 获取串口当前配置
    tcgetattr(fd, &opt);

    // 3. 设置串口为原始模式（关闭终端特性，用于纯数据通信）
    opt.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // 关闭行缓冲、回显、信号处理
    opt.c_iflag &= ~(BRKINT | ICRNL | INPCK | ISTRIP | IXON); // 关闭输入控制
    opt.c_oflag &= ~OPOST; // 关闭输出处理，数据直接发送

    // 4. 配置串口参数（和串口调试助手选项一一对应）
    set_data_bit(&opt, 8);   // 数据位：8 位
    set_parity(&opt, 'N');   // 校验位：无校验
    set_stopbit(&opt, 1);    // 停止位：1 位

    // 5. 配置波特率
    speed = com_set_speed(bound);
    cfsetispeed(&opt, speed); // 设置输入波特率
    cfsetospeed(&opt, speed); // 设置输出波特率

    // 6. 使配置立即生效
    tcsetattr(fd, TCSANOW, &opt);

    return fd;
}

// 串口接收缓冲区，最大接收 2014 字节数据
u_char rxbuffer[2014];
/**
 * @brief 串口接收数据回调函数：当串口收到数据时，uloop 自动调用此函数
 * @param uloop_fd 串口事件句柄（包含文件描述符）
 * @param events 触发的事件类型（本案例为读事件）
 */
static void rs485_receive_test(struct uloop_fd *uloop_fd, unsigned int events)
{
    int rev_ele; // 实际读到的字节数
    int i;

    // 1. 从串口读取数据到缓冲区，最多读 sizeof(rxbuffer)-1 字节
    rev_ele = read(uloop_fd->fd, rxbuffer, sizeof(rxbuffer) - 1);
    printf("read data begin:%d buffer %s", rev_ele, rxbuffer);

    // 2. 以十六进制格式打印接收到的数据，每 16 字节换行，方便查看
    for (i = 0; i < rev_ele; i++)
    {
        if (i % 16 == 0)
        {
            printf("\n");
        }
        printf("%02x ", rxbuffer[i]); // %02x：两位十六进制，不足补 0
    }
    printf("\nread data end\n");
}

u_int32_t count = 0; // 发送计数，记录发送次数
/**
 * @brief 定时发送回调函数：定时器触发时，uloop 自动调用此函数发送数据
 * @param t 定时器事件句柄
 */
void rs485_send_test(struct uloop_timeout *t)
{
    count++; // 发送次数+1
    // 要发送的测试数据帧
    char buf[] = {0xB2, 0x00, 0x00, 0x01, 0x4B, 0x00, 0x01, 0x00, 0x00, 0x00, 0xFE};
    // 向串口发送数据
    write(g_com_dev.fd, buf, sizeof(buf));
    printf("send buf count %d\n", count);

    // 重置定时器，1000 毫秒（1 秒）后再次触发发送
    uloop_timeout_set(t, 1000);
}

/**
 * @brief 程序主入口
 * @param argc 命令行参数个数
 * @param argv 命令行参数数组：argv[1]串口号，argv[2]波特率
 */
int main(int argc, char *argv[])
{
    // 1. 检查命令行参数数量，必须输入 2 个参数（串口号+波特率）
    if (argc != 3)
    {
        fprintf(stderr, "Please input correct serial and baudrate.\n");
        return -1;
    }

    // 2. 简单校验串口号格式（比如 /dev/ttyS0 长度为 10）
    if (strlen(argv[1]) != 10)
    {
        fprintf(stderr, "Please input correct serial. Eg:/dev/ttySx\n");
        return -1;
    }

    // 3. 校验波特率是否合法
    if (com_set_speed(atoi(argv[2])) == 0)
    {
        fprintf(stderr, "Please input correct baudrate. Eg:115200 \n");
        return -1;
    }

    // 4. 保存用户输入的串口号和波特率
    strcpy(serial, argv[1]);
    bound = atoi(argv[2]);
    printf("serial:%s\n", serial);
    printf("baudrate:%d\n", bound);

    // 5. 初始化 uloop 事件循环
    uloop_init();

    // 6. 初始化串口，并注册串口读事件
    g_com_dev.fd = com_dev_init();
    g_com_dev.cb = &rs485_receive_test; // 绑定接收回调函数
    uloop_fd_add(&g_com_dev, ULOOP_READ); // 监听串口读事件

    // 7. 初始化并注册定时发送事件
    g_time_send.cb = rs485_send_test; // 绑定发送回调函数
    uloop_timeout_set(&g_time_send, 1000); // 1000 毫秒后第一次触发发送

    printf("uart init \n");
    printf("状态监测 init \n");

    // 8. 启动事件循环，程序在此处一直运行，处理串口收发和定时任务
    uloop_run();

    return 0;
}