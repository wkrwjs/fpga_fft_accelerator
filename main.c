// ============================================================
//  main.c - 256-pt FFT (DMA) + 7-Seg + 4 Push Buttons + TFT + Text LCD
//  FFT path: AXI-Stream + DMA.  Peripherals: AXI-Lite/PIO.
//
//  Button mapping (S1..S4 = pushbutton reg bits 0..3):
//    S1 -> Delta
//    S2 -> Square
//    S3 -> Cosine (1st press) / MultiTone separation (2nd press, toggle)
//    S4 -> Receive a 256-sample signal from MATLAB over UART, FFT it
//          (via DMA), send the result back. Non-blocking timeout.
//
//  S4 protocol (matches fft256_uart_test.m):
//    board: "READY\n"  ->  PC: 256 x int16 LE (512 bytes)
//    board: "BEGIN\n", 256 lines "re,im\n", "END\n"
// ============================================================
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "xil_printf.h"
#include "xil_exception.h"
#include "xparameters.h"
#include "xscugic.h"
#include "xtime_l.h"
#include "xil_io.h"
#include "xil_cache.h"
#include "xuartps_hw.h"
#include "xaxidma.h"
#include "pushbutton.h"
#include "seven_seg.h"
#include "textlcd.h"
#include "tft_lcd.h"

// Console UART base (same UART that xil_printf uses).
#ifndef STDIN_BASEADDRESS
#define STDIN_BASEADDRESS  XPAR_XUARTPS_0_BASEADDR
#endif
#define UART_BASE  STDIN_BASEADDRESS

#define INTC_DEVICE_ID      XPAR_SCUGIC_0_DEVICE_ID
#define INTC_DEVICE_INT_ID  XPAR_FABRIC_PUSHBUTTON_0_INTR_INTR
#define SEG_BASE   XPAR_SEVEN_SEG_0_S00_AXI_BASEADDR
#define PB_BASE    XPAR_PUSHBUTTON_0_S00_AXI_BASEADDR
#define TLCD_BASE  XPAR_TEXTLCD_0_S00_AXI_BASEADDR

// ---- DMA / FFT ----
#define DMA_ID     XPAR_AXIDMA_0_DEVICE_ID
#define FFT_N      256
#define HW_CORE_NS 15360.0      // 768 cycles @ 50MHz, core unchanged
#define SW_PURE_US 235          // measured SW pure time (reused for 7-seg)

// ---- signal selectors ----
#define SIG_DELTA      0
#define SIG_SQUARE     1
#define SIG_COSINE     2
#define SIG_MULTITONE  3

#define RX_TIMEOUT_S   0.1      // S4: per-byte timeout (no data -> quick abort)

volatile int g_btn = 0;             // 0=none, 1..4 = S1..S4 just pressed
XScuGic InterruptController;
static XScuGic_Config *GicConfig;
static XAxiDma dma;

// ---- buffers ----
static int16_t x_re[FFT_N], x_im[FFT_N];
static int32_t hw_re[FFT_N], hw_im[FFT_N];
static int32_t orig[FFT_N];
static double  mag[FFT_N];
static u32     tx_buf[FFT_N];        // packed {im,re}
static u32     rx_buf[2*FFT_N];      // out_re | out_im (raw)
static int32_t raw_re[FFT_N], raw_im[FFT_N];

// ============================================================
//  helpers
// ============================================================
static int bitrev8(int x){ int r=0,b; for(b=0;b<8;b++) r|=((x>>b)&1)<<(7-b); return r; }
static int32_t sext24(u32 v){ v&=0x00FFFFFFu; if(v&0x00800000u) v|=0xFF000000u; return (int32_t)v; }

// ---- input generators (256-pt) ----
static void gen_delta(int16_t *re, int16_t *im){
    int i; for(i=0;i<FFT_N;i++){ re[i]=(i==0)?32767:0; im[i]=0; }
}
static void gen_square(int16_t *re, int16_t *im){
    int i; for(i=0;i<FFT_N;i++){ re[i]=(i<FFT_N/2)?16384:-16384; im[i]=0; }
}
static void gen_cosine_bin2(int16_t *re, int16_t *im){
    int i; for(i=0;i<FFT_N;i++){ re[i]=(int16_t)(16384.0*cos(2.0*3.14159265358979*2.0*i/FFT_N)); im[i]=0; }
}
#define MT_F1 (30.0/256.0)
#define MT_F2 (34.0/256.0)
static void gen_multitone(int16_t *re, int16_t *im){
    int i;
    for(i=0;i<FFT_N;i++){
        double v=8000.0*cos(2.0*3.14159265358979*MT_F1*i)+8000.0*cos(2.0*3.14159265358979*MT_F2*i);
        if(v>32767.0)v=32767.0; if(v<-32768.0)v=-32768.0;
        re[i]=(int16_t)v; im[i]=0;
    }
}

// ============================================================
//  UART: read one byte with timeout (non-blocking poll)
// ============================================================
static int uart_getc_timeout(u8 *out, double timeout_s)
{
    XTime t0, t;
    XTime_GetTime(&t0);
    while (!XUartPs_IsReceiveData(UART_BASE)) {
        XTime_GetTime(&t);
        if ((double)(t - t0) / (double)COUNTS_PER_SECOND > timeout_s)
            return 0;
    }
    *out = (u8)XUartPs_ReadReg(UART_BASE, XUARTPS_FIFO_OFFSET);
    return 1;
}

// ============================================================
//  HW FFT over DMA. end-to-end [ns]. result in natural order.
// ============================================================
static double fft_hw_run_dma(const int16_t *xr, const int16_t *xi,
                             int32_t *yr, int32_t *yi)
{
    int i; XTime t0,t1;
    XTime_GetTime(&t0);
    for(i=0;i<FFT_N;i++)
        tx_buf[i] = ((u32)(u16)xi[i]<<16) | (u32)(u16)xr[i];

    Xil_DCacheFlushRange((UINTPTR)tx_buf, FFT_N*4);
    Xil_DCacheFlushRange((UINTPTR)rx_buf, 2*FFT_N*4);


    XAxiDma_SimpleTransfer(&dma,(UINTPTR)rx_buf, 2*FFT_N*4, XAXIDMA_DEVICE_TO_DMA);
    XAxiDma_SimpleTransfer(&dma,(UINTPTR)tx_buf,   FFT_N*4, XAXIDMA_DMA_TO_DEVICE);
    while (XAxiDma_Busy(&dma,XAXIDMA_DEVICE_TO_DMA) ||
           XAxiDma_Busy(&dma,XAXIDMA_DMA_TO_DEVICE));


    Xil_DCacheInvalidateRange((UINTPTR)rx_buf, 2*FFT_N*4);

    for(i=0;i<FFT_N;i++){ raw_re[i]=sext24(rx_buf[i]); raw_im[i]=sext24(rx_buf[FFT_N+i]); }
    for(i=0;i<FFT_N;i++){ int p=bitrev8(i); yr[i]=raw_re[p]; yi[i]=raw_im[p]; }
    XTime_GetTime(&t1);
    return (double)(t1-t0)*1e9/(double)COUNTS_PER_SECOND;
}

// ============================================================
//  7-Segment : FND1=HW core[us], FND2=SW pure[us]
// ============================================================
static void seg7_show(int hw_core_us, int sw_us)
{
    if (hw_core_us > 9999) hw_core_us = 9999;
    if (sw_us      > 9999) sw_us      = 9999;
    int a3=(hw_core_us/1000)%10,a2=(hw_core_us/100)%10,a1=(hw_core_us/10)%10,a0=hw_core_us%10;
    int b3=(sw_us/1000)%10,     b2=(sw_us/100)%10,     b1=(sw_us/10)%10,     b0=sw_us%10;
    int fnd1=(a3<<12)|(a2<<8)|(a1<<4)|a0;
    int fnd2=(b3<<12)|(b2<<8)|(b1<<4)|b0;
    u32 seg_val=((u32)fnd1<<16)|(u32)fnd2;
    SEVEN_SEG_mWriteReg(SEG_BASE, SEVEN_SEG_S00_AXI_SLV_REG0_OFFSET, seg_val);
}

// ============================================================
//  Text LCD
// ============================================================
static void tlcd_line(int line, const char *s)
{
    int base_off = line ? 16 : 0;
    int done = 0, r, i;
    for (r = 0; r < 4; r++) {
        u32 v = 0;
        for (i = 0; i < 4; i++) {
            char c = ' ';
            if (!done) { if (s[r*4+i]=='\0') done=1; else c=s[r*4+i]; }
            v = (v << 8) | (u8)c;
        }
        TEXTLCD_mWriteReg(TLCD_BASE, base_off + r*4, v);
    }
}

// ============================================================
//  3x5 font + TFT helpers
// ============================================================
static const u8 font3x5[10][5] = {
    {7,5,5,5,7},{2,6,2,2,7},{7,1,7,4,7},{7,1,7,1,7},{5,5,7,1,1},
    {7,4,7,1,7},{7,4,7,5,7},{7,1,2,2,2},{7,5,7,5,7},{7,5,7,1,7}
};
static void tft_draw_digit(int d, int x, int y, int s, u16 col){
    int r,c; if (d<0||d>9) return;
    for (r=0;r<5;r++) for(c=0;c<3;c++)
        if (font3x5[d][r] & (1<<(2-c))) tft_fill_rect(x+c*s, y+r*s, s, s, col);
}
static void tft_draw_num(int n, int cx, int y, int s, u16 col){
    char buf[4]; int len=0,i,w,x0;
    if (n==0){ buf[len++]='0'; }
    else { int t=n; char tmp[4]; int l=0; while(t>0){tmp[l++]='0'+t%10; t/=10;} for(i=l-1;i>=0;i--)buf[len++]=tmp[i]; }
    w=len*3*s+(len-1)*s; x0=cx-w/2;
    for(i=0;i<len;i++) tft_draw_digit(buf[i]-'0', x0+i*(3*s+s), y, s, col);
}
static void plot_wave256(const int32_t *v, int n, int rx, int ry, int rw, int rh, u16 col){
    int i; int32_t vmax=1;
    for(i=0;i<n;i++){ int32_t a=v[i]<0?-v[i]:v[i]; if(a>vmax)vmax=a; }
    int yc=ry+rh/2, half=rh/2-2, xp=0, yp=0;
    tft_hline(rx, rx+rw, yc, C_GRAY);
    for(i=0;i<n;i++){
        int x=rx+(rw*i)/(n-1);
        int y=yc-(int)(((long long)v[i]*half)/vmax);
        if(i>0) tft_line(xp,yp,x,y,col); xp=x; yp=y;
    }
}
static void plot_spectrum256(const double *m, int n, int rx, int ry, int rw, int rh, u16 col){
    int i; double mmax=1.0;
    for(i=0;i<n;i++) if(m[i]>mmax) mmax=m[i];
    int base=ry+rh;
    tft_hline(rx, rx+rw, base, C_GRAY);
    for(i=0;i<n;i++){
        int x=rx+(rw*i)/n; int h=(int)((m[i]*(rh-2))/mmax);
        if(h<0)h=0; tft_vline(x, base-h, base, col);
    }
    int ticks[5]={0,64,128,192,255},t;
    for(t=0;t<5;t++){ int x=rx+(rw*ticks[t])/n; tft_draw_num(ticks[t], x, base+3, 1, C_WHITE); }
}
static void tft_draw_signal(void){
    int i;
    tft_clear(C_BLACK);
    tft_hline(0, TFT_W-1, TFT_H/2, C_GRAY);
    for(i=0;i<FFT_N;i++) orig[i]=(int32_t)x_re[i];
    plot_wave256(orig, FFT_N, 20, 12, 440, 110, C_GREEN);
    for(i=0;i<FFT_N;i++){ double re=(double)hw_re[i], im=(double)hw_im[i]; mag[i]=sqrt(re*re+im*im); }
    plot_spectrum256(mag, FFT_N, 20, 145, 440, 105, C_CYAN);
}

// ============================================================
//  Push button ISR / setup  (S1..S4 = bits 0..3)
// ============================================================
void ButtonISR(void *CallbackRef){
    char pb = PUSHBUTTON_mReadReg(PB_BASE, 0);
    PUSHBUTTON_mWriteReg(PB_BASE, 0, 0);
    if      (pb & 0x1) g_btn = 1;
    else if (pb & 0x2) g_btn = 2;
    else if (pb & 0x4) g_btn = 3;
    else if (pb & 0x8) g_btn = 4;
}
int SetupInterrupt(void){
    int Status;
    GicConfig = XScuGic_LookupConfig(INTC_DEVICE_ID);
    if (!GicConfig) return XST_FAILURE;
    Status = XScuGic_CfgInitialize(&InterruptController, GicConfig, GicConfig->CpuBaseAddress);
    if (Status != XST_SUCCESS) return XST_FAILURE;
    Xil_ExceptionRegisterHandler(XIL_EXCEPTION_ID_INT,
        (Xil_ExceptionHandler)XScuGic_InterruptHandler, &InterruptController);
    Xil_ExceptionEnable();
    Status = XScuGic_Connect(&InterruptController, INTC_DEVICE_INT_ID,
        (Xil_ExceptionHandler)ButtonISR, (void *)&InterruptController);
    if (Status != XST_SUCCESS) return XST_FAILURE;
    XScuGic_Enable(&InterruptController, INTC_DEVICE_INT_ID);
    return XST_SUCCESS;
}

// ============================================================
//  Common: FFT (DMA) on x_re/x_im (globals), show on all outputs
// ============================================================
static void process_and_show(const char *name, const char *hint, const char *src)
{
    double hw_e2e_ns, hw_core_ns; int i;

    hw_e2e_ns  = fft_hw_run_dma(x_re, x_im, hw_re, hw_im);
    hw_core_ns = HW_CORE_NS;   // core unchanged

    seg7_show((int)(hw_core_ns/1000.0+0.5), SW_PURE_US);
    tlcd_line(0, name);
    tlcd_line(1, hint);
    tft_draw_signal();

    xil_printf("\r\n======= %s (256-point, DMA, %s) =======\r\n", name, src);
    for (i = 0; i < FFT_N; i++)
        printf("  bin[%3d] = (%9ld, %9ld)\r\n", i, (long)hw_re[i], (long)hw_im[i]);
    printf("\r\n--- [A] HW core (reused) ---\r\n");
    printf("  HW core : %10.1f ns  (768 cycles @ 50MHz)\r\n", hw_core_ns);
    printf("\r\n--- [B] HW end-to-end (DMA) ---\r\n");
    printf("  HW total: %10.1f ns\r\n", hw_e2e_ns);
    printf("  transfer overhead = %10.1f ns\r\n", hw_e2e_ns - hw_core_ns);
}

// ============================================================
//  Locally-generated signal (S1/S2/S3)
// ============================================================
static void run_and_display(int sig)
{
    const char *name, *hint;
    switch (sig) {
        case SIG_DELTA:     gen_delta(x_re, x_im);       name="Delta";     hint="All bins flat"; break;
        case SIG_SQUARE:    gen_square(x_re, x_im);      name="Square";    hint="Odd bins only"; break;
        case SIG_COSINE:    gen_cosine_bin2(x_re, x_im); name="Cosine";    hint="Peak bin2 254"; break;
        case SIG_MULTITONE: gen_multitone(x_re, x_im);   name="MultiTone"; hint="Peak 30 & 34";  break;
        default: return;
    }
    process_and_show(name, hint, "local");
}

// ============================================================
//  S4: receive a 256-sample signal from MATLAB, FFT (DMA), send back.
//      Non-blocking with timeout -> never freezes the board.
// ============================================================
static void run_from_uart(void)
{
    int i; u8 lo, hi;
    double hw_e2e_ns, hw_core_ns;

    // 1) handshake
    xil_printf("READY\r\n");

    // 2) receive 256 int16 LE (512 bytes), with timeout
    for (i = 0; i < FFT_N; i++) {
        if (!uart_getc_timeout(&lo, RX_TIMEOUT_S) ||
            !uart_getc_timeout(&hi, RX_TIMEOUT_S)) {
            xil_printf("TIMEOUT: no MATLAB data, S4 aborted.\r\n");
            tlcd_line(0, "S4 UART timeout");
            tlcd_line(1, "run MATLAB 1st");
            return;
        }
        x_re[i] = (int16_t)(((u16)hi << 8) | (u16)lo);
        x_im[i] = 0;
    }

    // 3) HW FFT over DMA
    hw_e2e_ns  = fft_hw_run_dma(x_re, x_im, hw_re, hw_im);
    hw_core_ns = HW_CORE_NS;

    // 4) send results: BEGIN, EXACTLY 256 "re,im" lines, END
    xil_printf("BEGIN\r\n");
    for (i = 0; i < FFT_N; i++)
        xil_printf("%d,%d\r\n", (int)hw_re[i], (int)hw_im[i]);
    xil_printf("END\r\n");

    // 5) local displays
    seg7_show((int)(hw_core_ns/1000.0+0.5), SW_PURE_US);
    tlcd_line(0, "UART (PC)");
    tlcd_line(1, "MATLAB 256pt");
    tft_draw_signal();

    (void)hw_e2e_ns;
}

int main(void)
{
    int cos_state = 0;   // S3: 0 -> next S3 = Cosine, 1 -> next S3 = MultiTone
    XAxiDma_Config *cfg;

    XTime_SetTime(0);
    xil_printf("\r\n========================================\r\n");
    xil_printf("  256-pt FFT(DMA) + 7Seg + TFT + TextLCD\r\n");
    xil_printf("  S1=Delta S2=Square S3=Cosine(2x:MultiTone) S4=UART(MATLAB)\r\n");
    xil_printf("========================================\r\n");

    cfg = XAxiDma_LookupConfig(DMA_ID);
    if (!cfg) { xil_printf("DMA LookupConfig fail\r\n"); return XST_FAILURE; }
    XAxiDma_CfgInitialize(&dma, cfg);

    if (SetupInterrupt() != XST_SUCCESS) {
        xil_printf("Interrupt setup failed!\r\n");
        return XST_FAILURE;
    }

    run_and_display(SIG_DELTA);   // initial screen

    while (1) {
        if (g_btn) {
            int b = g_btn;
            g_btn = 0;

            if (b == 1) {
                cos_state = 0;
                run_and_display(SIG_DELTA);
            } else if (b == 2) {
                cos_state = 0;
                run_and_display(SIG_SQUARE);
            } else if (b == 3) {
                if (cos_state == 0) { run_and_display(SIG_COSINE);    cos_state = 1; }
                else                { run_and_display(SIG_MULTITONE); cos_state = 0; }
            } else if (b == 4) {
                cos_state = 0;
                run_from_uart();          // safe: times out instead of hanging
            }
        }
    }
    return 0;
}
