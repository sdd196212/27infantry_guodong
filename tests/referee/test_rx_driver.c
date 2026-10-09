#include <setjmp.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "referee.h"
#include "fifo.h"
#include "user_usart.h"
#include "referee_task.h"
#include "CRC8_CRC16.h"
#define CHECK(e) do { if (!(e)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#e); exit(1); } } while(0)
USART_TypeDef uart1_regs, uart6_regs;
static DMA_Stream_TypeDef rx_regs, tx_regs, rx1_regs, tx1_regs;
DMA_HandleTypeDef hdma_usart6_rx={&rx_regs,0}, hdma_usart6_tx={&tx_regs,0};
DMA_HandleTypeDef hdma_usart1_rx={&rx1_regs,0}, hdma_usart1_tx={&tx1_regs,0};
UART_HandleTypeDef huart6={USART6,&hdma_usart6_rx,&hdma_usart6_tx};
UART_HandleTypeDef huart1={USART1,&hdma_usart1_rx,&hdma_usart1_tx};
extern uint8_t usart6_buf[2][USART_RX_BUF_LENGHT];
extern fifo_s_t referee_fifo;
void USART6_IRQHandler(void);
static jmp_buf task_exit;
static int inject_packet;
void osDelay(uint32_t ms) {
    (void)ms;
    if(inject_packet==2) {
        inject_packet=0; rx_regs.CR&=~DMA_SxCR_EN; uart6_regs.CR3&=~USART_CR3_DMAR;
        return;
    }
    if(inject_packet) {
        uint8_t *frame=usart6_buf[0];
        int mode=inject_packet;
        inject_packet=0;
        memset(frame,0,26); frame[0]=0xa5; frame[1]=17;
        append_CRC8_check_sum(frame,5); frame[5]=1; frame[6]=2;
        frame[7]=3; frame[17]=80;
        append_CRC16_check_sum(frame,26);
        if(mode==5) {
            /* 完整帧已经由 DMA 接收，随后尾部噪声触发错误并进入空闲。
             * 清错误不能丢弃前面已经收到的完整合法帧。 */
            frame[26]=0xff;
            rx_regs.NDTR=485;
            uart6_regs.SR=UART_FLAG_IDLE|USART_SR_ORE|USART_SR_FE|USART_SR_NE|USART_SR_PE;
            USART6_IRQHandler();
            return;
        }
        if(mode==3 || mode==4) {
            unsigned received;
            unsigned length=26;
            if(mode==4) {
                /* 一帧载荷损坏，紧随一帧完整数据；不得放松 CRC 校验。 */
                memcpy(frame+26,frame,26);
                frame[10]^=1;
                length=52;
            }
            /* 模拟字节已进入 DMA，但每字节都报告 NE。
             * 依据 IDLE/EIE 决定是否派发 IRQ，避免模拟硬件不会发出的中断。
             * 中途轮询一次，验证错误不会重置已交付游标造成重复数据。 */
            for(received=1;received<=length;received++) {
                rx_regs.NDTR=512-received;
                uart6_regs.SR|=USART_SR_NE;
                if(received==13) uart6_regs.SR|=UART_FLAG_IDLE;
                if((uart6_regs.SR&UART_FLAG_IDLE) || (uart6_regs.CR3&USART_CR3_EIE))
                    USART6_IRQHandler();
                if(received==13) referee_rx_poll_dma();
            }
            uart6_regs.SR|=UART_FLAG_IDLE;
            USART6_IRQHandler();
            return;
        }
        rx_regs.NDTR=486; uart6_regs.SR=UART_FLAG_IDLE;
        USART6_IRQHandler();
        return;
    }
    longjmp(task_exit,1);
}
uint32_t HAL_GetTick(void) { return 0; }
void HAL_NVIC_DisableIRQ(int irq) { (void)irq; }
void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
void detect_hook(uint8_t toe) { (void)toe; }
int HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *d,uint16_t n) { (void)u;(void)d;(void)n;return 0; }
int HAL_UART_Receive_DMA(UART_HandleTypeDef *u,uint8_t *d,uint16_t n) { (void)u;(void)d;(void)n;return 0; }
int HAL_UART_Transmit_DMA(UART_HandleTypeDef *u,uint8_t *d,uint16_t n) { (void)u;(void)d;(void)n;return 0; }
static void start_task(void) { if(setjmp(task_exit)==0) referee_usart_task(NULL); }
int main(void) {
    unsigned i;
    inject_packet=5; start_task();
    CHECK(referee_parser_debug.valid_frames==1 && get_robot_id()==3);
    CHECK(referee_parser_debug.input_bytes==27);
    /* 后续用例从空的诊断计数开始，避免与本次接收计数耦合。 */
    memset((void *)&referee_rx_debug,0,sizeof(referee_rx_debug));
    start_task();
    /* 模拟 DMA 已收满 M0 并自动切到 M1，又收到 3 字节才出现 IDLE。
     * 正确行为是按先后顺序交付 512+3 字节，旧驱动仅交付最后 3 字节。 */
    for(i=0;i<512;i++) usart6_buf[0][i]=(uint8_t)i;
    usart6_buf[1][0]=0x91; usart6_buf[1][1]=0x92; usart6_buf[1][2]=0x93;
    rx_regs.CR |= DMA_SxCR_CT;
    rx_regs.NDTR=509; hdma_usart6_rx.flags=DMA_LISR_TCIF1;
    uart6_regs.SR=UART_FLAG_IDLE; USART6_IRQHandler();
    referee_rx_poll_dma();
    CHECK(fifo_s_used(&referee_fifo)==515);
    for(i=0;i<512;i++) CHECK((uint8_t)fifo_s_get(&referee_fifo)==(uint8_t)i);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x91);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x92);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x93);
    CHECK((rx_regs.CR & DMA_SxCR_EN)!=0 && rx_regs.NDTR==509);
    usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
    referee_rx_poll_reset();
    referee_rx_poll_dma();
    /* DMA 中断先执行时，随后 IDLE 不应再次交付已处理的满块。 */
    memset(usart6_buf[0],0x42,512); usart6_buf[1][0]=0x43;
    rx_regs.CR|=DMA_SxCR_CT; rx_regs.NDTR=511;
    hdma_usart6_rx.flags=DMA_LISR_TCIF1;
    referee_rx_dma_irq_handler(); referee_rx_poll_dma(); CHECK(fifo_s_used(&referee_fifo)==513);
    uart6_regs.SR=UART_FLAG_IDLE; USART6_IRQHandler(); referee_rx_poll_dma();
    CHECK(fifo_s_used(&referee_fifo)==513);
    for(i=0;i<512;i++) CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x42);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x43);
    referee_rx_dma_irq_handler(); CHECK(fifo_s_used(&referee_fifo)==0);
    usart6_init(usart6_buf[0], usart6_buf[1], USART_RX_BUF_LENGHT);
    referee_rx_poll_reset();
    referee_rx_poll_dma();

    /* CT=0 表示刚收满 M1；没有 IDLE 时也必须立即交付完整块。 */
    memset(usart6_buf[1],0x64,512); rx_regs.CR|=DMA_SxCR_CT;
    referee_rx_poll_reset();
    rx_regs.CR&=~DMA_SxCR_CT;
    rx_regs.NDTR=512; hdma_usart6_rx.flags=DMA_LISR_TCIF1;
    referee_rx_dma_irq_handler(); referee_rx_poll_dma(); CHECK(fifo_s_used(&referee_fifo)==512);
    uart6_regs.SR=UART_FLAG_IDLE; USART6_IRQHandler(); referee_rx_poll_dma();
    CHECK(fifo_s_used(&referee_fifo)==512);
    for(i=0;i<512;i++) CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x64);

    /* 无 IDLE 时不读 DR；到空闲时清错，保留已收到的三个字节和 UI TX。 */
    tx_regs.CR=DMA_SxCR_EN; tx_regs.NDTR=77; tx_regs.PAR=123;
    usart6_buf[0][0]=0x31; usart6_buf[0][1]=0x32; usart6_buf[0][2]=0x33;
    rx_regs.NDTR=509;
    uart6_regs.SR=USART_SR_ORE;
    USART6_IRQHandler();
    CHECK((uart6_regs.SR&USART_SR_ORE)!=0 && rx_regs.NDTR==509);
    CHECK(referee_rx_debug.uart_error_events==0);
    uart6_regs.SR|=UART_FLAG_IDLE;
    USART6_IRQHandler();
    CHECK((uart6_regs.SR&USART_SR_ORE)==0 && (rx_regs.CR&DMA_SxCR_EN));
    CHECK(rx_regs.NDTR==509 && (rx_regs.CR&DMA_SxCR_CT)==0);
    CHECK(tx_regs.CR==DMA_SxCR_EN && tx_regs.NDTR==77 && tx_regs.PAR==123);
    CHECK(referee_rx_debug.uart_error_events==1 && referee_rx_debug.restart_count==0);
    referee_rx_poll_dma();
    CHECK(fifo_s_used(&referee_fifo)==3);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x31);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x32);
    CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x33);
    hdma_usart6_rx.flags=DMA_LISR_TEIF1|DMA_LISR_TCIF1;
    rx_regs.CR&=~DMA_SxCR_EN;
    referee_rx_dma_irq_handler();
    CHECK(hdma_usart6_rx.flags==0 && (rx_regs.CR&DMA_SxCR_EN));
    CHECK(referee_rx_debug.dma_error_events==1 && referee_rx_debug.restart_count==1);
    CHECK(fifo_s_used(&referee_fifo)==0);

    /* 初始化必须清除历史错误、选择 M0，并启用 TC/TE/DME 中断。 */
    rx_regs.CR|=DMA_SxCR_CT; hdma_usart6_rx.flags=DMA_LISR_TCIF1|DMA_LISR_DMEIF1;
    uart6_regs.SR=UART_FLAG_IDLE|USART_SR_ORE;
    usart6_init(usart6_buf[0],usart6_buf[1],512);
    CHECK(hdma_usart6_rx.flags==0 && uart6_regs.SR==0);
    CHECK((rx_regs.CR&DMA_SxCR_CT)==0);
    CHECK((rx_regs.CR&(DMA_IT_TC|DMA_IT_TE|DMA_IT_DME))==(DMA_IT_TC|DMA_IT_TE|DMA_IT_DME));
    CHECK((uart6_regs.CR3&USART_CR3_DMAR)!=0 && (uart6_regs.CR3&USART_CR3_EIE)==0);

    /* FIFO 满时报告丢失字节，不越界、不让一次溢出关闭后续接收。 */
    memset(usart6_buf[0],0x22,512); memset(usart6_buf[1],0x22,512);
    for(i=0;i<3;i++) {
        if (i & 1U) rx_regs.CR &= ~DMA_SxCR_CT;
        else rx_regs.CR |= DMA_SxCR_CT;
        rx_regs.NDTR=512; hdma_usart6_rx.flags=DMA_LISR_TCIF1;
        referee_rx_dma_irq_handler(); referee_rx_poll_dma();
    }
    CHECK(fifo_s_used(&referee_fifo)==1024 && referee_rx_debug.fifo_drop_bytes==512);
    for(i=0;i<1024;i++) CHECK((uint8_t)fifo_s_get(&referee_fifo)==0x22);

    /* 真正通过 UART 中断 -> 真实 FIFO -> 任务 -> CRC -> 遥测读取。 */
    inject_packet=1; start_task();
    CHECK(get_robot_id()==3);
    CHECK(referee_parser_debug.valid_frames==1 && referee_parser_debug.status_frames==1);
    CHECK(referee_parser_debug.input_bytes==26);
    CHECK(referee_parser_debug.last_cmd_id==0x0201 && referee_parser_debug.last_payload_length==17);
    { referee_telemetry_t t; referee_get_telemetry(&t);
      CHECK(t.status_valid && t.chassis_power_limit_w==80); }
    { uint32_t restarts=referee_rx_debug.restart_count;
      inject_packet=2; start_task();
      CHECK(referee_rx_debug.restart_count==restarts+1);
      CHECK((rx_regs.CR&DMA_SxCR_EN) && (uart6_regs.CR3&USART_CR3_DMAR)); }
    /* 连续 NE 不能丢弃尚未交付的合法帧，或重复交付已经轮询的前缀。 */
    { uint32_t restarts=referee_rx_debug.restart_count;
      uint32_t errors=referee_rx_debug.uart_error_events;
      inject_packet=3; start_task();
      CHECK(referee_parser_debug.valid_frames==1 && get_robot_id()==3);
      CHECK(referee_parser_debug.input_bytes==26);
      CHECK(referee_rx_debug.restart_count==restarts);
      CHECK(referee_rx_debug.uart_error_events==errors+2);
      CHECK(referee_rx_debug.last_uart_error==USART_SR_NE);
      CHECK((uart6_regs.SR&USART_SR_NE)==0);
      CHECK(rx_regs.NDTR==486 && (rx_regs.CR&DMA_SxCR_EN)); }
    /* NE 并不保证数据正确：坏帧必须拒绝，随后合法帧仍应恢复解析。 */
    { uint32_t restarts=referee_rx_debug.restart_count;
      inject_packet=4; start_task();
      CHECK(referee_parser_debug.input_bytes==52);
      CHECK(referee_parser_debug.crc16_errors==1);
      CHECK(referee_parser_debug.valid_frames==1 && get_robot_id()==3);
      CHECK(referee_rx_debug.restart_count==restarts); }
    /* 空闲时即使 NE 伴随其他错误，也不重置 DMA 的位置或当前缓冲区。 */
    { const uint32_t other_errors[]={USART_SR_ORE,USART_SR_FE,USART_SR_PE};
      for(i=0;i<sizeof(other_errors)/sizeof(other_errors[0]);i++) {
          uint32_t restarts=referee_rx_debug.restart_count;
          rx_regs.NDTR=300; rx_regs.CR|=DMA_SxCR_CT;
          uart6_regs.SR=UART_FLAG_IDLE|USART_SR_NE|other_errors[i];
          USART6_IRQHandler();
          CHECK(referee_rx_debug.restart_count==restarts);
          CHECK(rx_regs.NDTR==300 && (rx_regs.CR&DMA_SxCR_EN) && (rx_regs.CR&DMA_SxCR_CT));
      } }
    puts("Referee RX: DMA/IDLE ordering, full blocks, error recovery, overflow, NE continuity and CRC recovery PASS");
    return 0;
}


