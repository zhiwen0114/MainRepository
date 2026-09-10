#include "ld2451.h"

/* 命令帧头尾定义 */
#define CMD_HEADER_FD        0xFD
#define CMD_HEADER_FC        0xFC
#define CMD_HEADER_FB        0xFB
#define CMD_HEADER_FA        0xFA
#define CMD_FOOTER_04        0x04
#define CMD_FOOTER_03        0x03
#define CMD_FOOTER_02        0x02
#define CMD_FOOTER_01        0x01

/* 上报数据帧头尾 */
#define FRAME_HEADER_F4      0xF4
#define FRAME_HEADER_F3      0xF3
#define FRAME_HEADER_F2      0xF2
#define FRAME_HEADER_F1      0xF1
#define FRAME_FOOTER_F8      0xF8
#define FRAME_FOOTER_F7      0xF7
#define FRAME_FOOTER_F6      0xF6
#define FRAME_FOOTER_F5      0xF5

/* 命令字 */
#define CMD_ENABLE_CONFIG    0x00FF
#define CMD_END_CONFIG       0x00FE
#define CMD_SET_DETECT_PARAM 0x0002
#define CMD_GET_DETECT_PARAM 0x0012
#define CMD_SET_SENSITIVITY  0x0003
#define CMD_GET_SENSITIVITY  0x0013
#define CMD_GET_VERSION      0x00A0
#define CMD_SET_BAUDRATE     0x00A1
#define CMD_FACTORY_RESET    0x00A2
#define CMD_REBOOT           0x00A3

/* 内部变量 */
static UART_HandleTypeDef *ld2451_huart = NULL;
static uint8_t rx_buffer[UART_BUFFER_SIZE];
static volatile uint8_t rx_complete_flag = 0;
static volatile uint16_t rx_data_len = 0;
static LD2451_RadarData_t radar_data = {0};

/* 内部函数声明 */
static void process_radar_data(uint8_t* data, uint16_t len);
static void parse_radar_frame(uint8_t* payload, uint16_t payload_len, LD2451_RadarData_t* data);

/* ==================== 初始化 ==================== */
void LD2451_Init(UART_HandleTypeDef *huart)
{
    ld2451_huart = huart;
    rx_complete_flag = 0;
    rx_data_len = 0;
    /* 启用空闲中断 */
    __HAL_UART_ENABLE_IT(ld2451_huart, UART_IT_IDLE);
     /* 启动 DMA 接收 */
    HAL_UART_Receive_DMA(ld2451_huart, (uint8_t*)rx_buffer, UART_BUFFER_SIZE);
}

/* ==================== 发送命令 ==================== */
void LD2451_SendCommand(uint16_t cmd_word, uint8_t* cmd_value, uint8_t value_len)
{
    uint8_t tx_buf[128];
    uint8_t idx = 0;
    uint16_t data_len = 2 + value_len;  // 命令字2字节 + 命令值长度
    
    /* 帧头: FD FC FB FA */
    tx_buf[idx++] = CMD_HEADER_FD;
    tx_buf[idx++] = CMD_HEADER_FC;
    tx_buf[idx++] = CMD_HEADER_FB;
    tx_buf[idx++] = CMD_HEADER_FA;
    
    /* 帧内数据长度（2字节，小端） */
    tx_buf[idx++] = (uint8_t)(data_len & 0xFF);
    tx_buf[idx++] = (uint8_t)((data_len >> 8) & 0xFF);
    
    /* 命令字（2字节，小端） */
    tx_buf[idx++] = (uint8_t)(cmd_word & 0xFF);
    tx_buf[idx++] = (uint8_t)((cmd_word >> 8) & 0xFF);
    
    /* 命令值 */
    if (cmd_value != NULL && value_len > 0) {
        memcpy(&tx_buf[idx], cmd_value, value_len);
        idx += value_len;
    }
    
    /* 帧尾: 04 03 02 01 */
    tx_buf[idx++] = CMD_FOOTER_04;
    tx_buf[idx++] = CMD_FOOTER_03;
    tx_buf[idx++] = CMD_FOOTER_02;
    tx_buf[idx++] = CMD_FOOTER_01;
    
    /* 阻塞发送 */
    HAL_UART_Transmit(ld2451_huart, tx_buf, idx, 100);
}

void LD2451_EnableConfig(void)
{
    uint8_t value[2] = {0x01, 0x00};  // 0x0001 小端
    LD2451_SendCommand(CMD_ENABLE_CONFIG, value, 2);
}

void LD2451_EndConfig(void)
{
    LD2451_SendCommand(CMD_END_CONFIG, NULL, 0);
}

void LD2451_SetDetectParam(uint8_t max_distance, uint8_t direction, 
                            uint8_t min_speed, uint8_t delay_time)
{
    uint8_t value[4] = {max_distance, direction, min_speed, delay_time};
    LD2451_SendCommand(CMD_SET_DETECT_PARAM, value, 4);
}

void LD2451_SetSensitivity(uint8_t trigger_count, uint8_t snr_threshold)
{
    uint8_t value[4] = {trigger_count, snr_threshold, 0x00, 0x00};
    LD2451_SendCommand(CMD_SET_SENSITIVITY, value, 4);
}

/* ==================== 配置雷达（可选） ==================== */
void LD2451_ConfigRadar(void)
{
    HAL_Delay(500);  // 等待雷达稳定
    
    LD2451_EnableConfig();
    HAL_Delay(50);
    
    // 100米、只检测靠近、最小速度0km/h、无目标延迟1秒
    LD2451_SetDetectParam(100, 0x01, 0, 1);
    HAL_Delay(50);
    
    // 触发次数2次，信噪比阈值6（若误报多，降低灵敏度 改成8）
    LD2451_SetSensitivity(2, 8);
    HAL_Delay(50);
    
    LD2451_EndConfig();
    HAL_Delay(50);
}

/* ==================== 数据解析（内部） ==================== */
static void parse_radar_frame(uint8_t* payload, uint16_t payload_len, LD2451_RadarData_t* data)
{
    uint8_t i;
    uint8_t target_num;
    uint16_t expected_len;
    
    if (payload_len < 2) {
        data->frame_valid = 0;
        return;
    }
    
    target_num = payload[0];  // 目标数量
    
    /* 校验数据长度：1字节目标数量 + 1字节报警信息 + target_num * 5字节目标信息 */
    expected_len = 2 + target_num * 5;
    if (payload_len < expected_len) {
        data->frame_valid = 0;
        return;
    }
    
    data->target_num = target_num;
    data->alarm = payload[1];  // 报警信息
    data->frame_valid = 1;
    
    /* 每个目标5字节：角度1 + 距离1 + 速度方向1 + 速度值1 + 信噪比1 */
    for (i = 0; i < target_num && i < 10; i++) {
        uint16_t offset = 2 + i * 5;
        
        data->targets[i].angle = payload[offset] - 0x80;   // 实际角度 = 上报值 - 0x80，可能为负
        data->targets[i].distance = payload[offset + 1];   // 距离（米），0-100
        data->targets[i].speed_dir = payload[offset + 2];  // 速度方向：0x00远离，0x01靠近
        data->targets[i].speed = payload[offset + 3];      // 速度值（km/h），0-120
        data->targets[i].snr = payload[offset + 4];        // 信噪比
    }
}

static void process_radar_data(uint8_t* data, uint16_t len)
{
    uint16_t data_len;
    uint16_t footer_pos;
    
    if (len < 10) return;
    
    /* 检查帧头: F4 F3 F2 F1 */
    if (data[0] != FRAME_HEADER_F4 || data[1] != FRAME_HEADER_F3 ||
        data[2] != FRAME_HEADER_F2 || data[3] != FRAME_HEADER_F1) {
        return;
    }
    
    /* 帧内数据长度（2字节，小端） */
    data_len = data[4] | (data[5] << 8);
    
    /* 校验帧尾 */
    footer_pos = 6 + data_len;
    if (footer_pos + 4 > len) return;
    
    if (data[footer_pos] != FRAME_FOOTER_F8 || 
        data[footer_pos + 1] != FRAME_FOOTER_F7 ||
        data[footer_pos + 2] != FRAME_FOOTER_F6 || 
        data[footer_pos + 3] != FRAME_FOOTER_F5) {
        return;
    }
    
    /* 解析有效数据 */
    parse_radar_frame(&data[6], data_len, &radar_data);
}

/* ==================== 获取数据（供主循环调用） ==================== */
uint8_t LD2451_GetRadarData(LD2451_RadarData_t *output)
{
    if (!rx_complete_flag) {
        return 0;  // 无新数据
    }
    
    /* 禁止中断，防止在处理过程中被修改 */
    __disable_irq();
    rx_complete_flag = 0;
    __enable_irq();
    
    /* 处理接收到的数据 */
    process_radar_data(rx_buffer, rx_data_len);
    
    /* 重新启动DMA接收 */
    HAL_UART_Receive_DMA(ld2451_huart, (uint8_t*)rx_buffer, UART_BUFFER_SIZE);
    
    if (radar_data.frame_valid && output != NULL) {
        memcpy(output, &radar_data, sizeof(LD2451_RadarData_t));
        radar_data.frame_valid = 0;  // 清空，避免重复读取
        return 1;  // 有有效数据
    }
    
    return 0;  // 数据无效
}

/* ==================== 中断回调（需在 stm32xxxx_it.c 中调用） ==================== */
void LD2451_RxIdleCallback(void)
{
    if (ld2451_huart != NULL) {
        /* 获取DMA剩余字节数，计算已接收长度 */
        rx_data_len = UART_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(ld2451_huart->hdmarx);
        rx_complete_flag = 1;
    }
}


void LD2451_RxErrorCallback(void)
{
    if (ld2451_huart != NULL) {
        /* 清除错误标志并重新启动接收 */
        __HAL_UART_CLEAR_OREFLAG(ld2451_huart);
        __HAL_UART_CLEAR_NEFLAG(ld2451_huart);
        __HAL_UART_CLEAR_FEFLAG(ld2451_huart);
        __HAL_UART_CLEAR_PEFLAG(ld2451_huart);
        HAL_UART_Receive_DMA(ld2451_huart, (uint8_t*)rx_buffer, UART_BUFFER_SIZE);
    }
}