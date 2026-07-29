/*********************************************************************************************************************
 * NRF24L01+ / SI24R1 2.4G 无线收发模块驱动（软件 SPI — 逐飞库 GPIO 位操作）
 *
 * 引脚配置：SCK=B23  MOSI=B12  MISO=B27  CSN=B5  CE=B13（软件 SPI）
 * 详细接线、添加步骤、使用示例见 NRF24L01.h 文件头注释
 *
 * 实现说明：
 *   1. 软件 SPI Mode 0 (CPOL=0, CPHA=0)，MSB first
 *   2. 所有 SPI 操作都会同时返回 STATUS 寄存器值作为协议要求
 *   3. CE 引脚控制收发状态：高电平=TX/RX 模式中，低电平=待机
 *   4. 本驱动使用通道 0，5 字节地址，32 字节载荷，2Mbps + 0dBm
 *
 * NRF24L01+ SPI 协议细节（必须严格遵守）：
 *   - 每次 CSN 拉低后，MOSI 发送的第 1 字节为命令，MISO 同时返回 STATUS
 *   - 读寄存器：发 0x00|reg → STATUS → data
 *   - 写寄存器：发 0x20|reg → STATUS → 数据字节
 *   - 写/读 载荷前需确保对应 FIFO 有空/有数据
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "NRF24L01.h"

/* ==================== 引脚配置（软件 SPI） ====================
 * SCK=B23  MOSI=B12  MISO=B27  CSN=B5  CE=B13 */
#define NRF24_SCK_PIN           B23
#define NRF24_MOSI_PIN          B12
#define NRF24_MISO_PIN          B27
#define NRF24_CSN_PIN           B5
#define NRF24_CE_PIN            B13

/* ==================== 射频参数 ==================== */
#define NRF24_RF_CHANNEL        40          /* 信道 40 → 2440MHz（避开 WiFi 常用信道） */
#define NRF24_PAYLOAD_MAX       32          /* 最大载荷字节数 */

/* ==================== 时序参数 ==================== */
#define NRF24_CPU_MHZ           80u         /* CPU 主频 */
#define NRF24_SPI_DELAY()       delay_cycles(20)    /* 半周期延时，SCLK≈2MHz */
#define NRF24_DELAY_MS(ms)      delay_cycles((uint32_t)(ms) * NRF24_CPU_MHZ * 1000u)

/* ==================== 电平操作宏 ==================== */
#define NRF24_W_SCK(x)          gpio_set_level(NRF24_SCK_PIN, (x))
#define NRF24_W_MOSI(x)         gpio_set_level(NRF24_MOSI_PIN, (x))
#define NRF24_W_CSN(x)          gpio_set_level(NRF24_CSN_PIN, (x))
#define NRF24_W_CE(x)           gpio_set_level(NRF24_CE_PIN, (x))
#define NRF24_R_MISO()          gpio_get_level(NRF24_MISO_PIN)

/* ==================== 地址与载荷（编译期常量，方便修改） ==================== */
static const uint8_t s_tx_addr[NRF24_ADDR_WIDTH]   = NRF24_TX_ADDR;      /* 发送地址 */
static const uint8_t s_rx_addr_p0[NRF24_ADDR_WIDTH] = NRF24_RX_ADDR_P0;  /* 通道0 接收地址 */

/*********************************************************************************************************************
 * 内部函数：软件 SPI 收发一个字节，同时返回 STATUS（NRF24L01+ 协议要求）
 * 参    数：tx_byte=发送的命令/数据字节
 * 返 回 值：MISO 上收到的字节（SPI 第 1 字节时 = STATUS）
 * 说    明：CSN 由调用者控制，本函数只处理 SCK/MOSI/MISO
 ********************************************************************************************************************/
static uint8_t NRF24_SPI_Transfer(uint8_t tx_byte)
{
    uint8_t rx_byte = 0;
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        /* 先放 MOSI（高位在前），从机在 SCK 上升沿采样 */
        NRF24_W_MOSI((tx_byte & 0x80) ? 1 : 0);
        tx_byte <<= 1;

        NRF24_SPI_DELAY();
        NRF24_W_SCK(1);                                 /* SCK 上升沿 */
        NRF24_SPI_DELAY();

        /* SCK 上升沿后读 MISO */
        rx_byte <<= 1;
        if (NRF24_R_MISO())
        {
            rx_byte |= 0x01;
        }

        NRF24_W_SCK(0);                                 /* SCK 下降沿，准备下一位 */
        NRF24_SPI_DELAY();
    }
    return rx_byte;
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_ReadReg
 * 功    能：读单个寄存器（R_REGISTER 命令格式：000A AAAA）
 * 参    数：reg=寄存器地址（0x00~0x1D）
 * 返 回 值：寄存器值
 * 说    明：CSN↓ → 发 0x00|reg → STATUS(丢弃) → 发 0xFF 空字节 → 收到 data → CSN↑
 ********************************************************************************************************************/
uint8_t NRF24L01_ReadReg(uint8_t reg)
{
    uint8_t data;

    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_R_REGISTER | (reg & 0x1F));  /* 命令+地址 */
    data = NRF24_SPI_Transfer(NRF24_CMD_NOP);                  /* 空字节换数据 */
    NRF24_W_CSN(1);

    return data;
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_WriteReg
 * 功    能：写单个寄存器（W_REGISTER 命令格式：001A AAAA）
 * 参    数：reg=寄存器地址  data=要写入的值
 * 说    明：CSN↓ → 发 0x20|reg → STATUS(丢弃) → 发 data → CSN↑
 ********************************************************************************************************************/
void NRF24L01_WriteReg(uint8_t reg, uint8_t data)
{
    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_W_REGISTER | (reg & 0x1F));
    NRF24_SPI_Transfer(data);
    NRF24_W_CSN(1);
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_ReadRegs
 * 功    能：连续读多个寄存器（地址自动递增，用于读 5 字节地址等）
 ********************************************************************************************************************/
void NRF24L01_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t i;

    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_R_REGISTER | (reg & 0x1F));
    for (i = 0; i < len; i++)
    {
        buf[i] = NRF24_SPI_Transfer(NRF24_CMD_NOP);
    }
    NRF24_W_CSN(1);
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_WriteRegs
 * 功    能：连续写多个寄存器（用于写 5 字节地址等）
 ********************************************************************************************************************/
void NRF24L01_WriteRegs(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_W_REGISTER | (reg & 0x1F));
    for (i = 0; i < len; i++)
    {
        NRF24_SPI_Transfer(buf[i]);
    }
    NRF24_W_CSN(1);
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_GetStatus
 * 功    能：读 STATUS 寄存器（发送 NOP 命令，返回的字节就是 STATUS）
 * 返 回 值：STATUS 寄存器值
 ********************************************************************************************************************/
uint8_t NRF24L01_GetStatus(void)
{
    uint8_t status;

    NRF24_W_CSN(0);
    status = NRF24_SPI_Transfer(NRF24_CMD_NOP);
    NRF24_W_CSN(1);

    return status;
}

/*********************************************************************************************************************
 * 内部函数：清 STATUS 中断标志位
 * 说    明：向 STATUS 的 bit6/5/4 写 1 即可清除对应中断标志
 ********************************************************************************************************************/
static void NRF24_ClearStatus(void)
{
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_CLEAR_MASK);
}

/*********************************************************************************************************************
 * 内部函数：发送 SPI 命令（无额外数据字节的命令，如 FLUSH_TX / FLUSH_RX）
 ********************************************************************************************************************/
static void NRF24_SendCmd(uint8_t cmd)
{
    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(cmd);
    NRF24_W_CSN(1);
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_FlushTX / NRF24L01_FlushRX
 * 功    能：清空 TX / RX FIFO（对外的 FIFO 操作接口）
 ********************************************************************************************************************/
void NRF24L01_FlushTX(void) { NRF24_SendCmd(NRF24_CMD_FLUSH_TX); }
void NRF24L01_FlushRX(void) { NRF24_SendCmd(NRF24_CMD_FLUSH_RX); }

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_Init
 * 功    能：初始化 NRF24L01+ 模块
 * 说    明：
 *   - GPIO 初始化（CE 低=待机，CSN 高=未选中）
 *   - 配置：5 字节地址、自动应答、自动重发（250us×3次）
 *   - 射频：信道 40 (2440MHz)，2Mbps，0dBm
 *   - 通道 0：32 字节载荷
 *   - 上电后默认进入接收模式（PRIM_RX=1），可调 NRF24L01_TXMode() 切发送
 ********************************************************************************************************************/
void NRF24L01_Init(void)
{
    /* ---- 1. GPIO 初始化 ---- */
    gpio_init(NRF24_SCK_PIN,  GPO, 0, GPO_PUSH_PULL);  /* SCK  推挽输出，空闲低 */
    gpio_init(NRF24_MOSI_PIN, GPO, 0, GPO_PUSH_PULL);  /* MOSI 推挽输出 */
    gpio_init(NRF24_MISO_PIN, GPI, 0, GPI_PULL_UP);    /* MISO 浮空输入+上拉 */
    gpio_init(NRF24_CSN_PIN,  GPO, 1, GPO_PUSH_PULL);  /* CSN  推挽输出，初始高 */
    gpio_init(NRF24_CE_PIN,   GPO, 0, GPO_PUSH_PULL);  /* CE   推挽输出，初始低=待机 */

    /* 释放总线 */
    NRF24_W_SCK(0);
    NRF24_W_MOSI(0);
    NRF24_W_CE(0);
    NRF24_W_CSN(1);
    NRF24_DELAY_MS(10);                                 /* 等待模块上电稳定 */

    /* ---- 2. 配置自动应答 ---- */
    NRF24L01_WriteReg(NRF24_REG_EN_AA, 0x01);           /* 仅通道 0 开启自动应答 */

    /* ---- 3. 使能接收通道 ---- */
    NRF24L01_WriteReg(NRF24_REG_EN_RXADDR, 0x01);       /* 仅使能通道 0 */

    /* ---- 4. 地址宽度：5 字节 ---- */
    NRF24L01_WriteReg(NRF24_REG_SETUP_AW, 0x03);        /* 11 = 5 字节 */

    /* ---- 5. 自动重发：延时 250us×(0+1)=250us，重发 3 次 ---- */
    NRF24L01_WriteReg(NRF24_REG_SETUP_RETR, 0x03);      /* ARD=0(250us) ARC=3 */

    /* ---- 6. 射频信道：40 → 2440MHz ---- */
    NRF24L01_WriteReg(NRF24_REG_RF_CH, NRF24_RF_CHANNEL);

    /* ---- 7. 射频参数：2Mbps，0dBm，LNA 高增益 ---- */
    NRF24L01_WriteReg(NRF24_REG_RF_SETUP, 0x0F);        /* bit[4]=1(2Mbps) bit[2:1]=11(0dBm) bit[0]=1(LNA) */

    /* ---- 8. 写发送地址（5 字节）---- */
    NRF24L01_WriteRegs(NRF24_REG_TX_ADDR, s_tx_addr, NRF24_ADDR_WIDTH);

    /* ---- 9. 写通道 0 接收地址（5 字节，与 TX 同地址）---- */
    NRF24L01_WriteRegs(NRF24_REG_RX_ADDR_P0, s_rx_addr_p0, NRF24_ADDR_WIDTH);

    /* ---- 10. 通道 0 载荷宽度：32 字节 ---- */
    NRF24L01_WriteReg(NRF24_REG_RX_PW_P0, NRF24_PAYLOAD_MAX);

    /* ---- 10b. 启用动态载荷长度（DYNPD），与接收端保持一致 ---- */
    NRF24L01_WriteReg(NRF24_REG_DYNPD, 0x01);           /* 通道 0 动态载荷 */
    NRF24L01_WriteReg(NRF24_REG_FEATURE, 0x04);         /* EN_DPL=1 */

    /* ---- 11. 清空 FIFO ---- */
    NRF24_SendCmd(NRF24_CMD_FLUSH_TX);
    NRF24_SendCmd(NRF24_CMD_FLUSH_RX);

    /* ---- 12. 清除所有中断标志 ---- */
    NRF24_ClearStatus();

    /* ---- 13. 配置寄存器：CRC 2字节，上电，接收模式 ---- */
    NRF24L01_WriteReg(NRF24_REG_CONFIG,
        0x0E);  /* bit[3:2]=11(2字节CRC) bit[1]=1(上电) bit[0]=1(接收模式) */

    /* ---- 14. 延时等待晶振稳定，拉高 CE 进入接收 ---- */
    NRF24_DELAY_MS(2);
    NRF24_W_CE(1);                                      /* CE=1 进入接收模式 */
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_TXMode
 * 功    能：切换为发送模式
 * 说    明：CE↓→写 CONFIG PRIM_RX=0→清 FIFO→CE↑发送
 ********************************************************************************************************************/
void NRF24L01_TXMode(void)
{
    NRF24_W_CE(0);

    /* 写 CONFIG：保持 CRC 和 PWR_UP，PRIM_RX=0（发送） */
    NRF24L01_WriteReg(NRF24_REG_CONFIG, 0x0E);          /* 0x0E: CRC2+PWR_UP+PRIM_RX=0 */

    NRF24_SendCmd(NRF24_CMD_FLUSH_TX);
    NRF24_ClearStatus();

    /* CE 拉高触发发送（需等 W_TX_PAYLOAD 后再拉） */
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_RXMode
 * 功    能：切换为接收模式
 * 说    明：CE↓→清 FIFO→写 CONFIG PRIM_RX=1→CE↑接收
 ********************************************************************************************************************/
void NRF24L01_RXMode(void)
{
    NRF24_W_CE(0);

    NRF24L01_WriteReg(NRF24_REG_CONFIG, 0x0F);          /* PRIM_RX=1 */

    NRF24_SendCmd(NRF24_CMD_FLUSH_RX);
    NRF24_ClearStatus();

    NRF24_W_CE(1);                                      /* CE=1 进入接收 */
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_Send
 * 功    能：发送一包数据
 * 参    数：data=数据指针  len=数据长度（≤32）
 * 返 回 值：0=投递成功  1=FIFO 满
 * 说    明：写 TX 载荷 → 拉 CE 触发发送 → CE 保持高一段时间让数据发完
 *         调用后需反复查询 NRF24L01_TXDone() 确认发送完成
 ********************************************************************************************************************/
uint8_t NRF24L01_Send(const uint8_t *data, uint8_t len)
{
    uint8_t i, status;

    if (len > NRF24_PAYLOAD_MAX)
    {
        len = NRF24_PAYLOAD_MAX;
    }

    /* 检查 TX FIFO 是否满 */
    status = NRF24L01_GetStatus();
    if (status & NRF24_STATUS_TX_FULL)
    {
        NRF24_SendCmd(NRF24_CMD_FLUSH_TX);              /* 清空重来 */
    }

    /* 写 TX FIFO 有效载荷 */
    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_W_TX_PAYLOAD);
    for (i = 0; i < len; i++)
    {
        NRF24_SPI_Transfer(data[i]);
    }
    NRF24_W_CSN(1);

    /* CE 脉冲触发发送（≥10us），保持高等待发送完成 */
    NRF24_W_CE(1);
    NRF24_DELAY_MS(1);                                  /* 1ms 远大于 10us，确保触发 */

    return 0;
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_TXDone
 * 功    能：查询发送是否完成
 * 返 回 值：0=未完成  1=发送成功（TX_DS=1）或达到最大重发（MAX_RT=1）
 * 说    明：调用者根据 STATUS 的 TX_DS/MAX_RT 判断，完成需清标志
 ********************************************************************************************************************/
uint8_t NRF24L01_TXDone(void)
{
    uint8_t status = NRF24L01_GetStatus();

    if (status & NRF24_STATUS_TX_DS)
    {
        /* 发送成功：收到 ACK */
        NRF24_ClearStatus();
        return 1;
    }
    else if (status & NRF24_STATUS_MAX_RT)
    {
        /* 达到最大重发次数：发送失败（对方未应答） */
        NRF24_ClearStatus();
        NRF24_SendCmd(NRF24_CMD_FLUSH_TX);              /* 丢弃重发队列 */
        return 1;
    }

    return 0;                                           /* 还在发送中 */
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_DataReady
 * 功    能：查询是否有收到数据
 * 参    数：pipe=输出，数据来自哪个 RX 通道（0~5）
 * 返 回 值：0=无数据  1=有数据待读
 ********************************************************************************************************************/
uint8_t NRF24L01_DataReady(uint8_t *pipe)
{
    uint8_t status = NRF24L01_GetStatus();

    if (status & NRF24_STATUS_RX_DR)
    {
        /* 取 RX 通道号（STATUS bit3:1） */
        if (pipe != NULL)
        {
            *pipe = (status & NRF24_STATUS_RX_P_NO_MASK) >> 1;
        }
        return 1;
    }
    return 0;
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_ReadPayload
 * 功    能：读取收到的有效载荷数据
 * 参    数：data=接收缓冲区  len=期望读取的字节数（≤32）
 * 说    明：读完后自动清除 RX_DR 中断标志。RX FIFO 为空时调用无意义
 ********************************************************************************************************************/
void NRF24L01_ReadPayload(uint8_t *data, uint8_t len)
{
    uint8_t i;

    if (len > NRF24_PAYLOAD_MAX)
    {
        len = NRF24_PAYLOAD_MAX;
    }

    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_R_RX_PAYLOAD);
    for (i = 0; i < len; i++)
    {
        data[i] = NRF24_SPI_Transfer(NRF24_CMD_NOP);
    }
    NRF24_W_CSN(1);

    /* 清除 RX_DR 中断标志 */
    NRF24L01_WriteReg(NRF24_REG_STATUS, NRF24_STATUS_RX_DR);
}

/*********************************************************************************************************************
 * 函 数 名：NRF24L01_GetPayloadWidth
 * 功    能：读取 RX FIFO 顶部载荷的实际长度（需先启用 DYNPD）
 * 返 回 值：载荷字节数（1~32）
 * 说    明：必须在 NRF24L01_DataReady() 返回 1 之后调用才有效
 ********************************************************************************************************************/
uint8_t NRF24L01_GetPayloadWidth(void)
{
    uint8_t width;

    NRF24_W_CSN(0);
    NRF24_SPI_Transfer(NRF24_CMD_R_RX_PL_WID);
    width = NRF24_SPI_Transfer(NRF24_CMD_NOP);
    NRF24_W_CSN(1);

    return width;
}
