/*!
 * \file      main_pingpong.cpp
 *
 * \brief     Ping-Pong implementation
 *
 * \copyright Revised BSD License, see section \ref LICENSE.
 *
 * \code
 *                ______                              _
 *               / _____)             _              | |
 *              ( (____  _____ ____ _| |_ _____  ____| |__
 *               \____ \| ___ |    (_   _) ___ |/ ___)  _ \
 *               _____) ) ____| | | || |_| ____( (___| | | |
 *              (______/|_____)_|_|_| \__)_____)\____)_| |_|
 *              (C)2013-2018 Semtech
 *
 * \endcode
 *
 */

#include "mbed.h"
#include "sx126x-hal.h"
#include "sx126x.h"
//#include "debug.h"
 
#define SEND_PING_BEAT_US 200000
#define RX_TIMEOUT_US 200000

/* Set this flag to '1' to display debug messages on the console */
#define DEBUG_MESSAGE   1
 
/* Set this flag to '1' to use the LoRa modulation or to '0' to use FSK modulation */
#define USE_MODEM_LORA  1
#define USE_MODEM_FSK   !USE_MODEM_LORA
 
#define RF_FREQUENCY                                    866000000 // Hz
#define TX_OUTPUT_POWER                                 14        // 14 dBm
 
#if USE_MODEM_LORA == 1
 
    #define LORA_BANDWIDTH                              LORA_BW_125         // [0: 125 kHz,
                                                                  //  1: 250 kHz,
                                                                  //  2: 500 kHz,
                                                                  //  3: Reserved]
    #define LORA_SPREADING_FACTOR                       LORA_SF12         // [SF7..SF12]
    #define LORA_LOWDATARATEOPTIMIZE                    0
    #define LORA_CODINGRATE                             LORA_CR_4_5         // [1: 4/5,
                                                                  //  2: 4/6,
                                                                  //  3: 4/7,
                                                                  //  4: 4/8]
    #define LORA_PREAMBLE_LENGTH                        8         // Same for Tx and Rx
    #define LORA_SYMBOL_TIMEOUT                         5         // Symbols
    #define LORA_HEADER_TYPE                            LORA_PACKET_VARIABLE_LENGTH
    #define LORA_FHSS_ENABLED                           false  
    #define LORA_NB_SYMB_HOP                            4     
    #define LORA_IQ                                     LORA_IQ_NORMAL
    #define LORA_CRC_MODE                               LORA_CRC_OFF
 
#elif USE_MODEM_FSK == 1
 
    #define FSK_FDEV                                    25000     // Hz
    #define FSK_DATARATE                                19200     // bps
    #define FSK_BANDWIDTH                               RX_BW_93800     // Hz
    #define FSK_MODULATION_SHAPPING                     MOD_SHAPING_G_BT_05
    #define FSK_PREAMBLE_LENGTH                         5         // Same for Tx and Rx
    #define FSK_HEADER_TYPE                             RADIO_PACKET_VARIABLE_LENGTH
    #define FSK_CRC_MODE                                RADIO_CRC_2_BYTES_CCIT
    #define FSK_ADDR_FILTERING                          RADIO_ADDRESSCOMP_FILT_NODE;
    #define FSK_WHITENING_MODE                          RADIO_DC_FREE_OFF
    #define FSK_PREAMBLE_DETECTOR_MODE                  RADIO_PREAMBLE_DETECTOR_OFF
    #define FSK_SYNCWORD_LENGTH                         8
#else
    #error "Please define a modem in the compiler options."
#endif
 
#define RX_TIMEOUT_VALUE                                3500      // in ms
#define BUFFER_SIZE                                     64        // Define the payload size here
 
#if( defined ( TARGET_KL25Z ) || defined ( TARGET_LPC11U6X ) )
DigitalOut led( LED2 );
#else
DigitalOut led( LED1 );
#endif
 
 /*
 * Callback functions prototypes
 */
/*!
 * @brief Function to be executed on Radio Tx Done event
 */
void OnTxDone( void );
 
/*!
 * @brief Function to be executed on Radio Rx Done event
 */
void OnRxDone( void );
 
/*!
 * @brief Function executed on Radio Tx Timeout event
 */
void OnTxTimeout( void );
 
/*!
 * @brief Function executed on Radio Rx Timeout event
 */
void OnRxTimeout( void );
 
/*!
 * @brief Function executed on Radio Rx Error event
 */
void OnRxError( IrqErrorCode_t errCode );
 
/*!
 * @brief Function executed on Radio Fhss Change Channel event
 */
void OnFhssChangeChannel( uint8_t channelIndex );

typedef struct{
    RadioPacketTypes_t packetType;
    int8_t txPower;
    RadioRampTimes_t txRampTime;
    ModulationParams_t modParams;
    PacketParams_t packetParams;
    uint32_t rfFrequency;
    uint16_t irqTx;
    uint16_t irqRx;
    uint32_t txTimeout;
    uint32_t rxTimeout;
}RadioConfigurations_t;
RadioConfigurations_t radioConfiguration;
 
/*
 *  Global variables declarations
 */
typedef enum
{
    SEND_PACKET,
    WAIT_SEND_DONE,
    RECEIVE_PACKET,
    WAIT_RECEIVE_DONE,
    PACKET_RECEIVED,
}AppStates_t;
volatile AppStates_t State = SEND_PACKET;

typedef struct{
    bool rxDone;
    bool rxError;
    bool txDone;
    bool rxTimeout;
    bool txTimeout;
}RadioFlags_t;
RadioFlags_t radioFlags = {
	false, false, false, false, false
};
 
/*!
 * Radio events function pointer
 */
static RadioCallbacks_t RadioEvents = {
		&OnTxDone, &OnRxDone, NULL, NULL, NULL, &OnTxTimeout, &OnRxTimeout, &OnRxError, NULL
};

/*
 *  Global variables declarations
 */
//Radio Radio( NULL );
 
uint8_t BufferSize = BUFFER_SIZE;
uint8_t Buffer[BUFFER_SIZE];
 
int8_t RssiValue = 0;
int8_t SnrValue = 0;

void GetRssiSnr(int8_t *rssi, int8_t *snr);
SX126xHal Radio( D11, D12, D13, D7, D3, D5, NC, NC, A0, A1, A2, D8, &RadioEvents );

void SetToMaster(void);
void SetToSlave(void);
void RunMasterStateMachine();
void RunSlaveStateMachine();
void SetConfiguration(RadioConfigurations_t *config);
void ConfigureGeneralRadio(SX126xHal *radio, RadioConfigurations_t *config);
void ConfigureRadioTx(SX126xHal *radio, RadioConfigurations_t *config);
void ConfigureRadioRx(SX126xHal *radio, RadioConfigurations_t *config);

Serial serial(USBTX, USBRX);

uint8_t H_size = 4;

uint8_t sec_data[] = {"Hello World!"};
BusOut ant_sw(PC_11, PD_2);
Ticker fliper;

uint8_t *ant_sw_seq = NULL;
uint16_t seq_len = 0;
uint16_t seq_idx = 0;
void Antenna_Phase_Flip(void) {
    if (ant_sw_seq[seq_idx] == 1) {
        ant_sw.write(1);
    }
    else {
        ant_sw.write(2);
    }
    if (seq_idx++ == seq_len) {
        fliper.detach();
        free(ant_sw_seq);
    }
}

uint16_t Antenna_Switch_Sequence_Generation(uint8_t bytes[], uint16_t num_bytes,
                                            uint8_t codebook_length,
                                            uint8_t preamble_length,
                                            uint8_t **seq) {
  if (num_bytes == 0 || codebook_length < 2 || seq == NULL) {
    return 0;
  }

  // 1. 计算 valid_bits = log2(codebook_length)
  uint8_t valid_bits = 0;
  uint8_t temp_cb = codebook_length;
  while (temp_cb >>= 1) {
    valid_bits++;
  }

  // 2. 计算需要提取多少个索引元素
  // 总比特数 / valid_bits，向上取整
  uint32_t total_bits = (uint32_t)num_bytes * 8;
  uint16_t num_indices = (uint16_t)((total_bits + valid_bits - 1) / valid_bits);

  // 3. 构建 temp 数组并提取比特
  // 使用 calloc 确保初始化为 0，方便后补 0 的逻辑
  uint8_t *temp = (uint8_t *)calloc(num_indices, sizeof(uint8_t));
  if (!temp)
    return 0;

  for (uint32_t i = 0; i < total_bits; i++) {
    // 当前比特属于第几个 temp 元素
    uint16_t temp_idx = i / valid_bits;

    // 从 bytes 中提取对应的比特 (MSB First)
    uint8_t byte_val = bytes[i / 8];
    uint8_t bit = (byte_val >> (7 - (i % 8))) & 1;

    // 将比特压入 temp[temp_idx]
    // 如果是该元素的最后一个比特，或者 total_bits 结束了，
    // 这种左移方式会自动让不足 valid_bits 的元素在高位补0。
    temp[temp_idx] = (temp[temp_idx] << 1) | bit;
  }

  // 4. 计算 seq 总长度并分配内存
  // seq 长度 = 索引个数 * 每个码本的长度
  uint32_t total_seq_len = (uint32_t)num_indices * codebook_length +
                           (preamble_length + 1 + 3 + 8) * codebook_length;
  // 1 for SFD, 3 for num_segments, 8 for num_payload

  // 注意：如果 total_seq_len 超过 65535，uint16_t 会溢出
  *seq = (uint8_t *)malloc(total_seq_len * sizeof(uint8_t));
  if (!(*seq)) {
    free(temp);
    return 0;
  }
  uint8_t *payload_part =
      (*seq + ((preamble_length + 1 + 3 + 8) * codebook_length));

  /* fill other parts of the packet */
  // preamble
  for (uint8_t i = 0; i < preamble_length; i++) {
    for (uint8_t j = 0; j < codebook_length; j++) {
      (*seq)[i * codebook_length + j] = (j < (codebook_length >> 1));
    }
  }
  // SFD
  uint8_t *sfd_part = (*seq) + (preamble_length * codebook_length);
  for (uint8_t i = 0; i < codebook_length; i++) {
    sfd_part[i] = 0;
  }
  // number of segments
  uint8_t *segments_part = sfd_part + codebook_length;
  uint8_t num_segments = codebook_length;
  uint8_t temp_num_seg = num_segments;
  uint8_t e_num_seg = 0;
  while (temp_num_seg >>= 1)
    e_num_seg++;
  for (uint8_t i = 0; i < 3; i++) {
    if ((e_num_seg & (1 << (2 - i))) != 0) {
      for (uint8_t j = 0; j < codebook_length; j++) {
        segments_part[i * codebook_length + j] = (j < (codebook_length >> 1));
      }
    } else {
      for (uint8_t j = 0; j < codebook_length; j++) {
        segments_part[i * codebook_length + j] = 0;
      }
    }
  }
  // payload length part
  uint8_t *payload_len_part = segments_part + 3 * codebook_length;
  for (uint8_t i = 0; i < 8; i++) {
    if ((num_indices & (1 << (7 - i))) != 0) {
      for (uint8_t j = 0; j < codebook_length; j++) {
        payload_len_part[i * codebook_length + j] =
            (j < (codebook_length >> 1));
      }
    } else {
      for (uint8_t j = 0; j < codebook_length; j++) {
        payload_len_part[i * codebook_length + j] = 0;
      }
    }
  }

  // 5. 根据 temp 中的索引映射正交码 (Walsh-Hadamard 逻辑)
  for (uint16_t i = 0; i < num_indices; i++) {
    uint8_t row_idx = temp[i]; // 码本的行索引

    for (uint8_t col_idx = 0; col_idx < codebook_length; col_idx++) {
      /*
       * 动态生成 Walsh 码：
       * 第 i 行第 j 列的值 = (i & j) 的二进制中 1 的个数的奇偶性
       */
      uint8_t combined = row_idx & col_idx;
      uint8_t count = 0;
      while (combined) {
        count ^= (combined & 1);
        combined >>= 1;
      }

      // 存入输出序列 (0 或 1)
      (payload_part)[i * codebook_length + col_idx] = count;
    }
  }

  free(temp);
  return (uint16_t)total_seq_len;
}

int main( void ) 
{
    Radio.Reset();
    Radio.Init();
    serial.baud(115200);
    serial.printf("start up...\r\n");
    SetConfiguration(&radioConfiguration);
    ConfigureGeneralRadio(&Radio, &radioConfiguration);

    /* lora cdma variable initialization */
    ant_sw.write(1);
    seq_len = Antenna_Switch_Sequence_Generation(sec_data, 12, H_size, 8,&ant_sw_seq);

    memset(Buffer, 8, BUFFER_SIZE);

    Radio.SetPayload(Buffer, BufferSize);
    ConfigureRadioTx(&Radio, &radioConfiguration);
    Radio.SetTx(radioConfiguration.txTimeout);
    
    wait_us(393521);
    
    fliper.attach_us(&Antenna_Phase_Flip, 8192);
    while(true){}
}

 
void OnTxDone( void )
{
    radioFlags.txDone = true;
}
 
void OnRxDone( void )
{
    radioFlags.rxDone = true;
    debug_if( DEBUG_MESSAGE, "> OnRxDone\n\r" );
}
 
void OnTxTimeout( void )
{
    radioFlags.txTimeout = true;
    debug_if( DEBUG_MESSAGE, "> OnTxTimeout\n\r" );
}
 
void OnRxTimeout( void )
{
    radioFlags.rxTimeout = true;
    debug_if( DEBUG_MESSAGE, "> OnRxTimeout\n\r" );
}
 
void OnRxError( IrqErrorCode_t errCode )
{
    radioFlags.rxError = true;
    debug_if( DEBUG_MESSAGE, "> OnRxError\n\r" );
}

void SetConfiguration(RadioConfigurations_t *config){
    config->irqRx = IRQ_RX_DONE | IRQ_RX_TX_TIMEOUT;
    config->irqTx = IRQ_TX_DONE | IRQ_RX_TX_TIMEOUT;
    config->rfFrequency = RF_FREQUENCY;
    config->txTimeout = 0;
    config->rxTimeout = (uint32_t)(RX_TIMEOUT_US / 15.625);
    config->txPower = TX_OUTPUT_POWER;
    config->txRampTime = RADIO_RAMP_200_US;
    #if USE_MODEM_LORA == 1
        config->packetType = PACKET_TYPE_LORA;
        config->modParams.PacketType = PACKET_TYPE_LORA;
        config->modParams.Params.LoRa.Bandwidth = LORA_BANDWIDTH;
        config->modParams.Params.LoRa.CodingRate = LORA_CODINGRATE;
        config->modParams.Params.LoRa.LowDatarateOptimize = LORA_LOWDATARATEOPTIMIZE;
        config->modParams.Params.LoRa.SpreadingFactor = LORA_SPREADING_FACTOR;
        config->packetParams.PacketType = PACKET_TYPE_LORA;
        config->packetParams.Params.LoRa.CrcMode = LORA_CRC_MODE;
        config->packetParams.Params.LoRa.HeaderType = LORA_HEADER_TYPE;
        config->packetParams.Params.LoRa.InvertIQ = LORA_IQ;
        config->packetParams.Params.LoRa.PayloadLength = BUFFER_SIZE;
        config->packetParams.Params.LoRa.PreambleLength = LORA_PREAMBLE_LENGTH;
    #elif USE_MODEM_FSK == 1
        config->packetType = PACKET_TYPE_GFSK;
        config->modParams.PacketType = PACKET_TYPE_GFSK;
        config->modParams.Params.Gfsk.Bandwidth = FSK_BANDWIDTH;
        config->modParams.Params.Gfsk.BitRate = 1024000000 / FSK_DATARATE;
        config->modParams.Params.Gfsk.Fdev = FSK_FDEV * 1.048576;
        config->modParams.Params.Gfsk.ModulationShaping = FSK_MODULATION_SHAPPING;
        config->packetParams.PacketType = PACKET_TYPE_GFSK;
        config->packetParams.Params.Gfsk.AddrComp = FSK_ADDR_FILTERING;
        config->packetParams.Params.Gfsk.CrcLength = FSK_CRC_MODE;
        config->packetParams.Params.Gfsk.DcFree = FSK_WHITENING_MODE;
        config->packetParams.Params.Gfsk.HeaderType = FSK_HEADER_TYPE;
        config->packetParams.Params.Gfsk.PayloadLength = BUFFER_SIZE;
        config->packetParams.Params.Gfsk.PreambleLength = FSK_PREAMBLE_LENGTH;
        config->packetParams.Params.Gfsk.PreambleMinDetect = FSK_PREAMBLE_DETECTOR_MODE;
        config->packetParams.Params.Gfsk.SyncWordLength = FSK_SYNCWORD_LENGTH;
    #endif
}

void ConfigureGeneralRadio(SX126xHal *radio, RadioConfigurations_t *config){
    radio->SetPacketType(config->packetType);
    radio->SetPacketParams(&config->packetParams);
    radio->SetModulationParams(&config->modParams);
    radio->SetRfFrequency(config->rfFrequency);
    radio->SetTxParams(config->txPower, config->txRampTime);
    radio->SetInterruptMode();
    if(config->packetType == PACKET_TYPE_GFSK){
        uint8_t syncword[8] = {0xF0, 0x0F, 0x55, 0xAA, 0xF0, 0x0F, 0x55, 0xAA};
        radio->SetSyncWord(syncword);
    }
}

void ConfigureRadioTx(SX126xHal *radio, RadioConfigurations_t *config){
    radio->SetDioIrqParams(config->irqTx, config->irqTx, IRQ_RADIO_NONE, IRQ_RADIO_NONE);
}

void ConfigureRadioRx(SX126xHal *radio, RadioConfigurations_t *config){
    radio->SetDioIrqParams(config->irqRx, config->irqRx, IRQ_RADIO_NONE, IRQ_RADIO_NONE);
}

void GetRssiSnr(int8_t *rssi, int8_t *snr)
{
    PacketStatus_t pkt_stat;
    Radio.GetPacketStatus(&pkt_stat);    
    #if USE_MODEM_LORA == 1
        *rssi = pkt_stat.Params.LoRa.RssiPkt;
        *snr = pkt_stat.Params.LoRa.SnrPkt;
    #else
        *rssi = pkt_stat.Params.Gfsk.RssiSync;
    #endif
}
