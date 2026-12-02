# FPGA-Based FFT Accelerator

FPGA 기반 256-point FFT 연산가속기 및 데이터 처리 시스템 개발

## Project Overview

소프트웨어 기반 FFT 연산의 처리 속도를 개선하기 위해 Xilinx Zynq-7020 기반의 256-point FFT 하드웨어 연산가속기를 개발하였다. Radix-2 DIF 기반 파이프라인 구조를 설계하여 연산을 가속하고, AXI4-Stream 및 DMA를 적용하여 프로세서와 FPGA 간 데이터 전송 과정에서 발생하는 지연을 개선하였다.
<div align="center">

| 항목 | 내용 |
| --- | --- |
| 프로젝트 | FFT 연산가속기 기반 신호처리 파이프라인 개발 |
| 개발 기간 | 2026.03 ~ 2026.06 |
| 개발 형태 | 2인 팀 프로젝트 |
| 개발 플랫폼 | Xilinx Zynq-7020 |

</div>

## Tech Stack
<div align="center">

| 구분 | 기술 및 개발 환경 |
| --- | --- |
| Hardware | Xilinx Zynq-7020, ARM Cortex-A9, FPGA |
| Programming | Verilog HDL, C, MATLAB |
| Development Tools | Vivado, Xilinx SDK |
| Interface | AXI4-Lite, AXI4-Stream, UART |
| Digital Design | Radix-2 DIF, R2SDF, Pipelined Architecture |

</div>

## System Overview

Zynq-7020의 PS(Processing System)는 데이터 전송 및 시스템 제어를 담당하고, PL(Programmable Logic)은 FFT 연산 및 주변장치 제어를 수행하도록 구성하였다. FFT 연산 회로와 주변장치 제어 회로를 IP로 패키징하여 통합하고, AXI 인터페이스를 통해 PS와 PL 간 데이터를 연동하였다.
<p align="center">
  <img src="assets/block_design.png" width="80%" alt="System Block Design">
</p>

## Detailed Implementation

- FFT 연산가속기 설계: Radix-2 DIF 알고리즘 기반 256-point FFT 및 8-stage R2SDF(Radix-2 Single-path Delay Feedback) 파이프라인 구현
- IP 설계 및 패키징: FFT 연산 모듈과 Text LCD, TFT LCD, 7-Segment, Push Button 등 주변장치 제어 회로의 IP 패키징 및 시스템 통합
- PS-PL 인터페이스: AXI 기반 ARM 프로세서와 FPGA 간 데이터 및 제어 신호 연동
- 데이터 전송 최적화: AXI4-Lite 기반 데이터 전송 구조에 AXI4-Stream 및 DMA를 적용하여 데이터 전송 지연 개선
- 임베디드 소프트웨어: Xilinx SDK 기반 C 프로그래밍을 통한 FFT 연산 제어, 데이터 송수신 및 주변장치 연동
- 연산 검증: MATLAB 기반 FFT 참조 데이터 생성 및 UART를 통해 수신한 FPGA 연산 결과와 비교 검증
<p align="center">
  <img src="assets/fpga.png" width="80%" alt="FPGA Development Board">
</p>

## Achievements

- FPGA FFT 연산 시간 15.36μs 달성, ARM 소프트웨어 대비 약 15.3배 연산 속도 향상
- 데이터 전송을 포함한 전체 처리 시간을 477μs에서 142μs로 약 70% 단축
- 사용자 정의 IP 패키징 및 PS-PL 기반 하드웨어·소프트웨어 통합
- MATLAB 참조 연산 결과와 FPGA 출력 데이터 비교를 통한 연산 기능 검증
