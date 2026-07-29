/*********************************************************************************************************************
 * VOFA+ 上位机串口调参模块（FireWater + JustFloat 双协议 + 双向命令解析）
 *
 * 引脚配置与对外接口详见 vofa.h 文件头
 *
 * 实现说明：
 *   1. 上行（MCU→PC）：FireWater 走 printf 重定向，JustFloat 走 uart_write_buffer
 *   2. 下行（PC→MCU）：复用 debug 串口中断 RX → FIFO 环形缓冲 → 轮询解析命令
 *   3. 命令格式："name=value!"，支持 float / int / int16 / uint32 四种类型
 *   4. 若使用独立串口（非 UART_0），需手动在 isr.c 中添加该 UART 的 IRQHandler
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "vofa.h"

/* ==================== 模块内部变量 ==================== */
static vofa_protocol_enum  s_vofa_protocol  = VOFA_PROTOCOL_FIREWATER; /* 当前协议           */
static uint8_t             s_vofa_inited    = 0;                       /* 初始化标志         */

/* ---- 命令接收缓冲区（环形缓冲，由中断写入、主循环读出） ---- */
static uint8_t  s_cmd_buf[VOFA_CMD_BUF_SIZE];                          /* 命令接收 FIFO 缓存 */
static uint16_t s_cmd_wr = 0;                                          /* FIFO 写指针        */
static uint16_t s_cmd_rd = 0;                                          /* FIFO 读指针        */

/* ---- 可调参数注册表 ---- */
static vofa_param_t s_param_table[VOFA_MAX_PARAM_COUNT];               /* 参数注册表         */
static uint8_t      s_param_count = 0;                                 /* 已注册参数个数     */

/* ---- JustFloat 帧尾（IEEE 754 +Inf） ---- */
static const uint8_t s_justfloat_tail[VOFA_JUSTFLOAT_TAIL_LEN] = VOFA_JUSTFLOAT_TAIL;

/* ==================== 内部辅助函数声明 ==================== */
static void     vofa_cmd_put_byte(uint8_t byte);
static uint8_t  vofa_cmd_get_byte(uint8_t *byte);
static uint16_t vofa_cmd_available(void);
static uint8_t  vofa_parse_and_execute(const uint8_t *cmd, uint16_t len);
static int8_t   vofa_find_param(const char *name);

/*********************************************************************************************************************
 * 内部函数：将接收到的字节存入环形缓冲区（由中断回调或轮询调用）
 * 参    数：byte  接收到的单字节数据
 ********************************************************************************************************************/
static void vofa_cmd_put_byte(uint8_t byte)
{
    uint16_t next = (s_cmd_wr + 1) % VOFA_CMD_BUF_SIZE;
    if (next != s_cmd_rd)                           /* 环形缓冲区未满 */
    {
        s_cmd_buf[s_cmd_wr] = byte;
        s_cmd_wr = next;
    }
    /* 缓冲区满则丢弃该字节（避免阻塞中断） */
}

/*********************************************************************************************************************
 * 内部函数：从环形缓冲区取出一个字节
 * 参    数：byte  输出，存放读出的字节
 * 返 回 值：0=成功  1=缓冲区空
 ********************************************************************************************************************/
static uint8_t vofa_cmd_get_byte(uint8_t *byte)
{
    if (s_cmd_wr == s_cmd_rd)                       /* 缓冲区空 */
    {
        return 1;
    }
    *byte = s_cmd_buf[s_cmd_rd];
    s_cmd_rd = (s_cmd_rd + 1) % VOFA_CMD_BUF_SIZE;
    return 0;
}

/*********************************************************************************************************************
 * 内部函数：获取环形缓冲区中可读字节数
 * 返 回 值：可读字节数
 ********************************************************************************************************************/
static uint16_t vofa_cmd_available(void)
{
    if (s_cmd_wr >= s_cmd_rd)
    {
        return s_cmd_wr - s_cmd_rd;
    }
    else
    {
        return VOFA_CMD_BUF_SIZE - (s_cmd_rd - s_cmd_wr);
    }
}

/*********************************************************************************************************************
 * 内部函数：在参数表中查找参数
 * 参    数：name  参数名（字符串，区分大小写）
 * 返 回 值：索引 0~(VOFA_MAX_PARAM_COUNT-1)  成功；-1 未找到
 ********************************************************************************************************************/
static int8_t vofa_find_param(const char *name)
{
    uint8_t i;
    for (i = 0; i < s_param_count; i++)
    {
        if (strcmp(s_param_table[i].name, name) == 0)
        {
            return (int8_t)i;
        }
    }
    return -1;
}

/*********************************************************************************************************************
 * 内部函数：解析单条命令字符串（格式 "name=value" 或 "name=value!"），并执行赋值
 * 参    数：cmd 命令字符串（不含结束符 '!'，最大长度 VOFA_CMD_BUF_SIZE）
 *          len 命令字符串长度
 * 返 回 值：0=解析并执行成功  1=协议错误（找不到 '=' 或无匹配参数）
 * 说    明：解析出 name 和 value 后，根据注册表中的类型调用 sscanf 或 atof/atoi
 ********************************************************************************************************************/
static uint8_t vofa_parse_and_execute(const uint8_t *cmd, uint16_t len)
{
    char  name[VOFA_PARAM_NAME_MAX];
    char  value_str[32];
    int8_t idx;
    uint16_t i, eq_pos;

    if (len == 0 || len >= VOFA_CMD_BUF_SIZE)
    {
        return 1;
    }

    /* ---- 复制到可写缓冲区以便 sscanf / strchr 操作 ---- */
    char buf[VOFA_CMD_BUF_SIZE];
    for (i = 0; i < len && i < (VOFA_CMD_BUF_SIZE - 1); i++)
    {
        buf[i] = (char)cmd[i];
    }
    buf[i] = '\0';

    /* ---- 查找 '=' 位置 ---- */
    eq_pos = 0;
    while (eq_pos < len && buf[eq_pos] != '=')
    {
        eq_pos++;
    }
    if (eq_pos == 0 || eq_pos >= len)               /* 未找到 '='，或参数名为空 */
    {
        return 1;
    }

    /* ---- 提取参数名 ---- */
    uint16_t name_len = eq_pos;
    if (name_len >= VOFA_PARAM_NAME_MAX)
    {
        name_len = VOFA_PARAM_NAME_MAX - 1;
    }
    for (i = 0; i < name_len; i++)
    {
        name[i] = buf[i];
    }
    name[name_len] = '\0';

    /* ---- 在注册表中查找参数 ---- */
    idx = vofa_find_param(name);
    if (idx < 0)
    {
        return 1;                                   /* 未注册的参数，忽略 */
    }

    /* ---- 提取值字符串 ---- */
    uint16_t val_start = eq_pos + 1;
    if (val_start >= len)
    {
        return 1;                                   /* '=' 后面没有值 */
    }
    uint16_t val_len = len - val_start;
    if (val_len >= sizeof(value_str))
    {
        val_len = sizeof(value_str) - 1;
    }
    for (i = 0; i < val_len; i++)
    {
        value_str[i] = buf[val_start + i];
    }
    value_str[val_len] = '\0';

    /* ---- 根据参数类型执行赋值 ---- */
    switch (s_param_table[idx].type)
    {
    case VOFA_PARAM_FLOAT:
        {
            float fval;
            if (sscanf(value_str, "%f", &fval) == 1)
            {
                *(float *)(s_param_table[idx].ptr) = fval;
            }
            else
            {
                return 1;                           /* 数值解析失败 */
            }
        }
        break;

    case VOFA_PARAM_INT:
        {
            int ival;
            if (sscanf(value_str, "%d", &ival) == 1)
            {
                *(int *)(s_param_table[idx].ptr) = ival;
            }
            else
            {
                return 1;
            }
        }
        break;

    case VOFA_PARAM_INT16:
        {
            int ival;
            if (sscanf(value_str, "%d", &ival) == 1)
            {
                *(int16_t *)(s_param_table[idx].ptr) = (int16_t)ival;
            }
            else
            {
                return 1;
            }
        }
        break;

    case VOFA_PARAM_UINT32:
        {
            unsigned int uval;
            if (sscanf(value_str, "%u", &uval) == 1)
            {
                *(uint32_t *)(s_param_table[idx].ptr) = (uint32_t)uval;
            }
            else
            {
                return 1;
            }
        }
        break;

    default:
        return 1;
    }

    /* ---- 触发变更回调 ---- */
    if (s_param_table[idx].on_change != NULL)
    {
        s_param_table[idx].on_change();
    }

    return 0;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_Init
 * 功    能：初始化 VOFA 串口通信
 * 说    明：若复用 debug 串口（VOFA_SHARE_DEBUG_UART == 1），则仅确保 RX 中断已开启；
 *         否则新初始化一个独立 UART。
 *         注：当前版本使用中断回调方式接收命令，需在 isr.c 中配置对应 UART 的 IRQHandler。
 *         若使用独立串口，本函数会配置该 UART 并开启 RX 中断。
 ********************************************************************************************************************/
void VOFA_Init(void)
{
    if (s_vofa_inited)
    {
        return;                                     /* 避免重复初始化 */
    }

#if VOFA_SHARE_DEBUG_UART
    /* ---- 复用 debug 串口：UART 初始化已由 debug_init() 完成 ---- */
    /* 确保 RX 中断已开启（debug_init 中若 DEBUG_UART_USE_INTERRUPT=1 则已开启） */
    /* 如果 DEBUG_UART_USE_INTERRUPT 为 0，此处手动开启 RX 中断 */
    #if (DEBUG_UART_USE_INTERRUPT == 0)
    uart_set_interrupt_config(VOFA_UART_INDEX, UART_INTERRUPT_CONFIG_RX_ENABLE);
    #endif
#else
    /* ---- 使用独立串口：硬件初始化 ---- */
    uart_init(VOFA_UART_INDEX, VOFA_UART_BAUDRATE, VOFA_UART_TX_PIN, VOFA_UART_RX_PIN);
    uart_set_interrupt_config(VOFA_UART_INDEX, UART_INTERRUPT_CONFIG_RX_ENABLE);
    /* 注意：若使用独立 UART（如 UART_1），需要在 isr.c 的对应 IRQHandler
     *       的 RX 分支中调用 vofa_uart_rx_handler()，详见 vofa.h 说明 */
#endif

    /* ---- 清零环形缓冲区 ---- */
    s_cmd_wr = 0;
    s_cmd_rd = 0;

    s_vofa_inited = 1;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_SetProtocol
 * 功    能：切换 VOFA+ 数据发送协议
 * 参    数：proto  VOFA_PROTOCOL_FIREWATER / VOFA_PROTOCOL_JUSTFLOAT
 ********************************************************************************************************************/
void VOFA_SetProtocol(vofa_protocol_enum proto)
{
    s_vofa_protocol = proto;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_GetProtocol
 * 功    能：获取当前使用的协议
 * 返 回 值：vofa_protocol_enum
 ********************************************************************************************************************/
vofa_protocol_enum VOFA_GetProtocol(void)
{
    return s_vofa_protocol;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendFireWater
 * 功    能：以 FireWater 协议（CSV 文本）发送多通道数据到 VOFA+
 * 参    数：label   通道标签（可为 "" 或 NULL，表示无前缀）
 *          data    浮点数据数组指针（float[]）
 *          count   通道个数
 * 说    明：输出格式 = [label:]ch0,ch1,...,chN\n
 *         通过 printf 重定向发送，VOFA+ 端需选择 FireWater 引擎
 *         若同时有 printf 调试输出，数据会混在一起，建议仅开 VOFA 或关闭其他 printf
 ********************************************************************************************************************/
void VOFA_SendFireWater(const char *label, const float *data, uint8_t count)
{
    uint8_t i;

    if (data == NULL || count == 0)
    {
        return;
    }

    /* ---- 输出可选前缀（如 "pid:1.2,3.4\n" 中的 "pid:"） ---- */
    if (label != NULL && label[0] != '\0')
    {
        printf("%s:", label);
    }

    /* ---- 输出各通道数据，逗号分隔 ---- */
    for (i = 0; i < count; i++)
    {
        if (i > 0)
        {
            printf(",");
        }
        /* 打印浮点数，保留合适精度（%g 自动去除尾部多余零） */
        printf("%.4f", (double)data[i]);
    }

    /* ---- 换行符：FireWater 引擎必须遇到 '\n' 才触发一帧解析 ---- */
    printf("\n");
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendJustFloat
 * 功    能：以 JustFloat 协议（小端浮点数组）发送多通道数据到 VOFA+
 * 参    数：data    浮点数据数组指针（float[]）
 *          count   通道个数（≤ VOFA_JUSTFLOAT_MAX_CH）
 * 说    明：帧结构 = count×4 字节小端 float 数据 + 4 字节帧尾
 *         VOFA+ 端需选择 JustFloat 引擎，接收区域勾选"十六进制显示"
 *
 *         性能参考（80MHz, 115200bps）：
 *           - 1 通道 ≈ 0.7ms 帧间隔
 *           - 4 通道 ≈ 1.4ms 帧间隔
 *           - 10 通道 ≈ 2.8ms 帧间隔
 *         若需更高频率，建议提高波特率或减少通道数
 ********************************************************************************************************************/
void VOFA_SendJustFloat(const float *data, uint8_t count)
{
    uint8_t i;
    uint8_t frame_buf[VOFA_JUSTFLOAT_MAX_CH * 4 + VOFA_JUSTFLOAT_TAIL_LEN];

    if (data == NULL || count == 0 || count > VOFA_JUSTFLOAT_MAX_CH)
    {
        return;
    }

    /* ---- 逐通道编码：float → 4 字节小端格式 ---- */
    for (i = 0; i < count; i++)
    {
        uint32_t raw;
        /* 将 float 按位复制为 uint32，避免类型双关警告 */
        union { float f; uint32_t u; } conv;
        conv.f = data[i];
        raw = conv.u;

        frame_buf[i * 4 + 0] = (uint8_t)(raw & 0xFF);           /* 小端：低字节在前 */
        frame_buf[i * 4 + 1] = (uint8_t)((raw >> 8)  & 0xFF);
        frame_buf[i * 4 + 2] = (uint8_t)((raw >> 16) & 0xFF);
        frame_buf[i * 4 + 3] = (uint8_t)((raw >> 24) & 0xFF);
    }

    /* ---- 追加帧尾 ---- */
    frame_buf[count * 4 + 0] = s_justfloat_tail[0];
    frame_buf[count * 4 + 1] = s_justfloat_tail[1];
    frame_buf[count * 4 + 2] = s_justfloat_tail[2];
    frame_buf[count * 4 + 3] = s_justfloat_tail[3];

    /* ---- 整帧发送 ---- */
    uart_write_buffer(VOFA_UART_INDEX, frame_buf, count * 4 + VOFA_JUSTFLOAT_TAIL_LEN);
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendJustFloatRaw
 * 功    能：以 JustFloat 协议发送已编码为小端字节序的原始浮点数据
 * 参    数：raw_data   已编码的小端 float 字节数组
 *          byte_len   数据字节数（应为 通道数×4，不含帧尾）
 * 说    明：用于用户已自行打包浮点数据的场景，帧尾自动追加
 ********************************************************************************************************************/
void VOFA_SendJustFloatRaw(const uint8_t *raw_data, uint8_t byte_len)
{
    uint8_t frame_buf[VOFA_JUSTFLOAT_MAX_CH * 4 + VOFA_JUSTFLOAT_TAIL_LEN];
    uint8_t i;

    if (raw_data == NULL || byte_len == 0 || byte_len > (VOFA_JUSTFLOAT_MAX_CH * 4))
    {
        return;
    }

    /* ---- 复制数据区 ---- */
    for (i = 0; i < byte_len; i++)
    {
        frame_buf[i] = raw_data[i];
    }

    /* ---- 追加帧尾 ---- */
    frame_buf[byte_len + 0] = s_justfloat_tail[0];
    frame_buf[byte_len + 1] = s_justfloat_tail[1];
    frame_buf[byte_len + 2] = s_justfloat_tail[2];
    frame_buf[byte_len + 3] = s_justfloat_tail[3];

    uart_write_buffer(VOFA_UART_INDEX, frame_buf, byte_len + VOFA_JUSTFLOAT_TAIL_LEN);
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_RegisterParam
 * 功    能：注册一个可调参数，使其可被 VOFA+ 上位机通过串口命令远程修改
 * 参    数：name          参数名（不含 '=' 和 '!'），如 "Kp"、"Kd"
 *          ptr           参数变量地址
 *          type          参数类型（VOFA_PARAM_FLOAT / INT / INT16 / UINT32）
 *          on_change     参数变更后回调（可为 NULL）
 * 返 回 值：0=成功  1=失败（参数表已满或参数名为空或重名）
 * 说    明：注册后，VOFA+ 发送 "Kp=1.5!" 即可自动修改 *ptr 的值
 *         若 on_change 回调非空，赋值成功后自动调用一次
 *         同名参数会被拒绝（返回 1），需先 UnregisterParam
 ********************************************************************************************************************/
uint8_t VOFA_RegisterParam(const char *name, void *ptr, vofa_param_type_enum type, void (*on_change)(void))
{
    uint8_t i;

    /* ---- 参数校验 ---- */
    if (name == NULL || name[0] == '\0' || ptr == NULL)
    {
        return 1;
    }
    if (s_param_count >= VOFA_MAX_PARAM_COUNT)
    {
        return 1;                                   /* 参数表已满 */
    }
    /* 检查重名 */
    for (i = 0; i < s_param_count; i++)
    {
        if (strcmp(s_param_table[i].name, name) == 0)
        {
            return 1;                               /* 已存在同名参数 */
        }
    }

    /* ---- 注册 ---- */
    strncpy(s_param_table[s_param_count].name, name, VOFA_PARAM_NAME_MAX - 1);
    s_param_table[s_param_count].name[VOFA_PARAM_NAME_MAX - 1] = '\0';
    s_param_table[s_param_count].ptr  = ptr;
    s_param_table[s_param_count].type = type;
    s_param_table[s_param_count].on_change = on_change;
    s_param_count++;

    return 0;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_UnregisterParam
 * 功    能：注销一个已注册的可调参数
 * 参    数：name  参数名
 * 说    明：将参数表中后续条目向前移动，保持表连续
 ********************************************************************************************************************/
void VOFA_UnregisterParam(const char *name)
{
    int8_t idx = vofa_find_param(name);
    uint8_t i;

    if (idx < 0)
    {
        return;                                     /* 未找到，无需操作 */
    }

    /* ---- 将后续参数前移 ---- */
    for (i = (uint8_t)idx; i < s_param_count - 1; i++)
    {
        s_param_table[i] = s_param_table[i + 1];
    }
    s_param_count--;

    /* ---- 清零最后一个槽位 ---- */
    s_param_table[s_param_count].name[0] = '\0';
    s_param_table[s_param_count].ptr      = NULL;
    s_param_table[s_param_count].type     = 0;
    s_param_table[s_param_count].on_change = NULL;
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_ProcessCommands
 * 功    能：从串口 RX 缓冲区读取并解析 VOFA+ 下发的调参命令
 * 说    明：需周期性调用（建议 1ms~25ms 周期，越短响应越快）
 *         命令格式: "name=value!"（'!' 为结束符）
 *         支持多条命令拼接: "Kp=1.5!Kd=0.3!" 会依次执行
 *
 *         数据来源自动适配：
 *         - 复用 debug 串口时：从 debug_read_ring_buffer()（debug_uart_fifo）取数
 *         - 独立 UART 时：从本模块内部 s_cmd_buf 环形缓冲取数
 *           此时需在 isr.c 中调用 vofa_uart_rx_handler() 将硬件 RX 数据送入 s_cmd_buf
 ********************************************************************************************************************/
void VOFA_ProcessCommands(void)
{
    static uint8_t  line_buf[VOFA_CMD_BUF_SIZE];    /* 行缓冲区（拼接到 '!'） */
    static uint16_t line_pos = 0;                   /* 行缓冲区当前写入位置 */
    uint8_t byte;

#if VOFA_SHARE_DEBUG_UART
    /* ---- 复用 debug 串口：先将 debug fifo 中的数据转存到内部环形缓冲 ---- */
    {
        uint8_t fifo_byte;
        /* 一次最多处理 16 字节，避免在 5ms 中断中阻塞过久 */
        uint8_t batch = 16;
        while (batch--)
        {
            if (debug_read_ring_buffer(&fifo_byte, 1) == 1)
            {
                vofa_cmd_put_byte(fifo_byte);
            }
            else
            {
                break;                              /* fifo 已空 */
            }
        }
    }
#endif

    /* ---- 逐字节读取并拼接命令行 ---- */
    while (vofa_cmd_get_byte(&byte) == 0)
    {
        if (byte == VOFA_CMD_TERMINATOR)            /* 遇到结束符 '!' */
        {
            if (line_pos > 0)
            {
                vofa_parse_and_execute(line_buf, line_pos);
                line_pos = 0;                       /* 重置行缓冲区，准备下一条命令 */
            }
        }
        else if (line_pos < (VOFA_CMD_BUF_SIZE - 1))
        {
            line_buf[line_pos++] = byte;
        }
        /* else: 行缓冲区满，丢弃此字节，等待 '!' 结束符触发重置 */
    }
}

/*********************************************************************************************************************
 * 函 数 名：VOFA_SendParamList
 * 功    能：将所有已注册的参数名及当前值一次性打印到 VOFA+
 * 说    明：格式为 FireWater 文本流: "params: name1=val1, name2=val2, ...\n"
 *         便于在 VOFA+ 端实时查看当前所有可调参数值
 ********************************************************************************************************************/
void VOFA_SendParamList(void)
{
    uint8_t i;

    if (s_param_count == 0)
    {
        printf("params: (none)\n");
        return;
    }

    printf("params:");
    for (i = 0; i < s_param_count; i++)
    {
        if (i > 0)
        {
            printf(",");
        }
        printf(" %s=", s_param_table[i].name);

        switch (s_param_table[i].type)
        {
        case VOFA_PARAM_FLOAT:
            printf("%.4f", (double)(*(float *)(s_param_table[i].ptr)));
            break;
        case VOFA_PARAM_INT:
            printf("%d", *(int *)(s_param_table[i].ptr));
            break;
        case VOFA_PARAM_INT16:
            printf("%d", *(int16_t *)(s_param_table[i].ptr));
            break;
        case VOFA_PARAM_UINT32:
            printf("%u", *(uint32_t *)(s_param_table[i].ptr));
            break;
        default:
            printf("?");
            break;
        }
    }
    printf("\n");
}

/*********************************************************************************************************************
 * 函 数 名：vofa_uart_rx_handler
 * 功    能：UART RX 中断回调处理函数（需在 isr.c 中调用）
 * 说    明：本函数从对应 UART 硬件读取一个字节并送入 VOFA 命令环形缓冲区
 *
 *         使用方式：
 *         对于 debug 共享模式（VOFA_SHARE_DEBUG_UART=1）：
 *           在 UART0_IRQHandler 的 RX 分支中，debug_interrupr_handler() 已将数据存入
 *           debug_uart_fifo。本模块的 VOFA_ProcessCommands() 需要改为从 fifo 读取。
 *           或在此处通过本函数直接抓取。
 *
 *         实际上是：复用 debug 串口时，数据先经 debug_interrupr_handler() 放入
 *         debug_uart_fifo，再由 VOFA_ProcessCommands() 通过 debug_read_ring_buffer()
 *         读出后调用 vofa_cmd_put_byte() 转存。直接调用本函数可跳过中间环节。
 *
 *         若使用独立 UART（如 UART_1），请在 isr.c 对应 UARTx_IRQHandler 的
 *         RX 分支中调用本函数。
 * 示例用法（isr.c 中 UART1_IRQHandler RX 分支）：
 *   case DL_UART_IIDX_RX:
 *       vofa_uart_rx_handler();   // <-- 添加这一行
 *       // 其他 RX 回调...
 *       break;
 ********************************************************************************************************************/
void vofa_uart_rx_handler(void)
{
    uint8_t data;

    /* 从 VOFA 配置的 UART 硬件读取一个字节（非阻塞查询） */
    if (uart_query_byte(VOFA_UART_INDEX, &data) == ZF_TRUE)
    {
        vofa_cmd_put_byte(data);
    }
}
