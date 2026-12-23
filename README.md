# OV7670 + MNIST 프로젝트 가이드 (Basys3 VGA / Zybo Z-7020 HDMI)

## 1. 가능 여부 및 구현 방향

- **Basys3 (XC7A35T, BRAM 1.8Mb, DDR 없음)**: VGA 출력은 적합하지만 풀 프레임버퍼 저장이 부담됨. **OV7670 입력을 실시간으로 축소/크롭하여 28x28(또는 32x32) 그레이스케일 ROI만 저장**하고, **양자화된 소형 MLP**로 MNIST 추론하는 방식 권장.
- **Zybo Z-7020 (XC7Z020, DDR3, PS+PL)**: DDR/VDMA 기반 프레임버퍼 구성이 가능해 **HDMI 출력이 수월**. MNIST 추론은 **PS(ARM)에서 C 고정소수점 구현**이 가장 빠르고 안정적이며, 필요 시 PL 가속기로 확장 가능.

---

## 2. 공통 시스템 목표
1. OV7670 카메라 영상 획득 (SCCB 설정 + PCLK/Vsync/Href/D[7:0] 캡처)
2. 영상 전처리: ROI 추출, 다운스케일, 그레이스케일/이진화, 28x28 MNIST 포맷화
3. MNIST 추론: 입력 784(28x28) -> 0~9 분류
4. 결과 오버레이: 원본/전처리 영상 + 예측 숫자/확률을 화면(VGA/HDMI)에 표시

### 공통 제약/핵심 포인트
- OV7670 출력 클럭(PCLK)과 FPGA 디스플레이 클럭 도메인이 다름 -> **CDC(비동기 FIFO/듀얼포트 BRAM)** 필요.
- 손글씨 인식 성능은 모델보다 **전처리(조명, 배경, 이진화 임계값, 중앙정렬)**가 좌우함.
- MNIST 모델은 학습된 FP32 모델을 그대로 쓰기보다 **INT8/INT16 고정소수점**으로 변환 권장.
- 실제 데모는 "종이의 흰 배경 + 굵은 검정 숫자" 환경에서 안정성이 높음.

---

## 3. 하드웨어/자원 비교

| 항목 | Basys3 | Zybo Z-7020 |
|---|---|---|
| FPGA | Artix-7 XC7A35T | Zynq-7000 XC7Z020 (PL) + ARM Cortex-A9 (PS) |
| 메모리 | BRAM 중심 (DDR 없음) | DDR3 + BRAM + OCM |
| 비디오 출력 | VGA (RGB444) | HDMI TX (TMDS) |
| 카메라 입력 | PMOD로 OV7670 연결 | PMOD/PL IO로 OV7670 연결 |
| 권장 추론 위치 | PL (소형 MLP) | PS (C) 또는 PL 가속 |
| 프레임버퍼 | 제한적 (ROI/라인버퍼 권장) | DDR 프레임버퍼 가능 |
| 난이도 | 중~상 (메모리/타이밍 제약) | 중 (시스템 구성은 크지만 여유 있음) |

---

## 4. 공통 모듈 설계

### 4.1 OV7670 인터페이스
- 신호: `PCLK, VSYNC, HREF, D[7:0], XCLK, SIOC, SIOD, RESET, PWDN`
- XCLK: FPGA에서 24MHz(또는 12~25MHz 범위) 생성 후 OV7670에 공급
- 데이터 포맷 권장: **RGB565** 또는 **YUV422** (전처리 단순화 위해 RGB565 또는 Y 채널 사용)
- 해상도 권장: QQVGA(160x120) 또는 QVGA(320x240)에서 다운스케일

#### SCCB 설정 (필수 레지스터 예시)
- COM7: 리셋/출력 포맷
- CLKRC: 내부 클럭 분주
- COM3/COM14/SCALING_XSC/SCALING_YSC: 스케일링
- TSLB/COM15: RGB565 설정
- AGC/AWB/AE: 초기에는 auto, 데모 환경 고정 시 manual 튜닝 고려

```verilog
// sccb_master.v (요약 스켈레톤)
module sccb_master #(
    parameter CLK_FREQ = 100_000_000,
    parameter SCCB_FREQ = 100_000
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       start,
    input  wire [7:0] dev_addr, // OV7670 write: 0x42
    input  wire [7:0] reg_addr,
    input  wire [7:0] data_in,
    output reg        busy,
    output reg        done,
    output reg        scl,
    inout  wire       sda
);
    // 상태머신: IDLE -> START -> ADDR -> REG -> DATA -> STOP
    // SDA는 open-drain 방식으로 구동 (write: '0' or Z)
    // SCL은 SCCB_FREQ에 맞춰 분주
endmodule
```

### 4.2 OV7670 캡처 모듈
```verilog
// ov7670_capture.v (RGB565 캡처 스켈레톤)
module ov7670_capture(
    input  wire        pclk,
    input  wire        vsync,
    input  wire        href,
    input  wire [7:0]  d,
    output reg  [16:0] pixel_addr, // 예: QQVGA용
    output reg  [15:0] pixel_data, // RGB565
    output reg         pixel_we,
    output reg         frame_done
);
    reg [7:0] byte_low;
    reg       byte_phase; // 0: first byte, 1: second byte

    always @(posedge pclk) begin
        pixel_we   <= 1'b0;
        frame_done <= 1'b0;
        if (vsync) begin
            pixel_addr <= 0;
            byte_phase <= 0;
        end else if (href) begin
            if (!byte_phase) begin
                byte_low   <= d;
                byte_phase <= 1'b1;
            end else begin
                pixel_data <= {byte_low, d}; // {R[4:0]G[5:3], G[2:0]B[4:0]}
                pixel_we   <= 1'b1;
                pixel_addr <= pixel_addr + 1'b1;
                byte_phase <= 1'b0;
            end
        end else begin
            byte_phase <= 1'b0;
        end
    end
endmodule
```

### 4.3 전처리 파이프라인 (MNIST용)
목표: 카메라 ROI -> 28x28 1채널(0~255)

1. **ROI 선택**: 화면 중앙 정사각형 영역 (예: 112x112)
2. **Grayscale**: `Y = (R*77 + G*150 + B*29) >> 8` (RGB565 확장 후)
3. **Downscale**: 112x112 -> 28x28 (4x4 평균/합산)
4. **이진화/정규화**: 임계값 적용(예: Otsu 간이 버전 또는 고정 임계값), 배경/글자 반전(MNIST는 검정 배경+흰 글자)
5. **중앙정렬(선택)**: bounding box 추출 후 20x20 중심 배치 + 패딩

```verilog
// preprocess_28x28.v (개념 스켈레톤)
module preprocess_28x28(
    input  wire        clk,
    input  wire        rst,
    input  wire        in_valid,
    input  wire [15:0] rgb565,
    input  wire [9:0]  x, y,
    output reg  [7:0]  mnist_pixel, // 0..255
    output reg  [9:0]  mnist_addr,  // 0..783
    output reg         mnist_we,
    output reg         mnist_frame_done
);
    // 1) ROI gate
    // 2) RGB565 -> grayscale
    // 3) 4x4 block accumulator -> 28x28
    // 4) threshold/invert
endmodule
```

### 4.4 MNIST 추론 (소형 MLP 권장)
- 입력: 784 bytes
- 모델 예시(현실적): `784 -> 64 -> 32 -> 10` 또는 더 작은 `784 -> 32 -> 10`
- 가중치: 학습 후 INT8 양자화, BRAM/ROM에 저장
- 연산: 누적기 16~32bit, ReLU, 마지막 argmax

```verilog
// mlp_mnist.v (개념 스켈레톤)
module mlp_mnist(
    input  wire        clk,
    input  wire        rst,
    input  wire        start,
    input  wire [7:0]  pixel_in,
    output reg  [9:0]  pixel_addr,
    output reg         busy,
    output reg         done,
    output reg  [3:0]  pred_digit,
    output reg  [15:0] pred_score
);
    // 상태머신: IDLE -> LOAD_INPUT -> L1_MAC -> L1_ACT -> L2_MAC -> ARGMAX -> DONE
    // weight ROM: layer1/layer2/bias
endmodule
```

---

## 5. 프로젝트 A: Basys3 + OV7670 + VGA + MNIST

### 5.1 목표 사양
- 입력: OV7670 QQVGA(160x120) RGB565
- 출력: VGA 640x480@60Hz
- 화면 구성: 좌측 카메라 영상(스케일업) + 우측 28x28 전처리 결과 + 예측 숫자
- 추론: 버튼 누를 때 1회 추론 또는 N프레임마다 자동 추론

### 5.2 Basys3 핀/클럭 계획
- 시스템 클럭: 100MHz (Basys3)
- 생성 클럭:
  - `clk_25mhz`: VGA 픽셀 클럭 (640x480)
  - `clk_24mhz`(또는 12MHz): OV7670 XCLK
- VGA: `hsync, vsync, vga_r[3:0], vga_g[3:0], vga_b[3:0]`
- OV7670: JB/JC PMOD 사용 (3.3V, PWDN/RESET 제어 포함)

### 5.3 PL 블록 다이어그램
```text
OV7670 -> SCCB Init
      -> Capture(PCLK domain) -> Dual-port RAM/Line buffer
      -> Preprocess(ROI/Gray/Downscale/Threshold) -> 28x28 RAM
      -> MLP Inference -> pred_digit
      -> VGA Renderer(25MHz) -> Basys3 VGA
```

### 5.4 권장 메모리 전략 (중요)
- QQVGA RGB565 풀프레임: 160*120*16bit = 307,200bit (~300Kb) -> BRAM 사용 가능하지만 여유가 적음.
- 더 안전한 방식:
  - 캡처 시 **ROI만 저장**하거나
  - **라인버퍼 + 즉시 다운스케일**로 28x28만 저장
  - VGA 표시용은 저해상도(예: 160x120 RGB332/RGB565) 1프레임 또는 단순화 버퍼 사용
- 최종 MNIST 입력 버퍼: 28*28*8bit = 6,272bit (매우 작음)

### 5.5 Basys3 소스 구성 (권장)
```text
basys3_ov7670_vga_mnist/
  src/
    top_basys3_ov7670_mnist.v
    clk_div.v
    vga_sync_640x480.v
    sccb_master.v
    ov7670_init_rom.v
    ov7670_capture.v
    frame_buffer_dualport.v      (또는 line_buffer.v)
    preprocess_28x28.v
    mnist_mlp.v
    mnist_weights_rom.v
    vga_overlay.v                (digit font overlay)
    debounce.v
  constr/
    basys3_ov7670_vga.xdc
  sim/
    tb_capture.v
    tb_preprocess.v
    tb_mlp.v
  python/
    train_mnist_mlp.py
    export_weights_hex.py
  README.md
```

### 5.6 핵심 소스 예시

#### VGA 타이밍 (640x480@60Hz)
```verilog
// vga_sync_640x480.v
module vga_sync_640x480(
    input  wire clk_25mhz,
    input  wire rst,
    output reg  hsync,
    output reg  vsync,
    output reg  video_on,
    output reg [9:0] x,
    output reg [9:0] y
);
    localparam H_DISPLAY=640, H_FP=16, H_SYNC=96, H_BP=48, H_TOTAL=800;
    localparam V_DISPLAY=480, V_FP=10, V_SYNC=2,  V_BP=33, V_TOTAL=525;

    always @(posedge clk_25mhz) begin
        if (rst) begin x<=0; y<=0; end
        else if (x == H_TOTAL-1) begin
            x <= 0;
            y <= (y == V_TOTAL-1) ? 0 : y + 1;
        end else begin
            x <= x + 1;
        end
    end

    always @(*) begin
        hsync    = ~((x >= H_DISPLAY+H_FP) && (x < H_DISPLAY+H_FP+H_SYNC));
        vsync    = ~((y >= V_DISPLAY+V_FP) && (y < V_DISPLAY+V_FP+V_SYNC));
        video_on = (x < H_DISPLAY) && (y < V_DISPLAY);
    end
endmodule
```

#### 숫자 오버레이 (간단 폰트 ROM)
```verilog
// vga_overlay.v (개념)
module vga_overlay(
    input  wire [9:0] x, y,
    input  wire [3:0] pred_digit,
    input  wire       pred_valid,
    input  wire [11:0] base_rgb,
    output reg  [11:0] out_rgb
);
    // 8x16 font ROM을 사용해 "PRED: X" 표시
    // 해당 픽셀 영역이면 흰색/녹색, 아니면 base_rgb 통과
endmodule
```

### 5.7 Basys3 작업 단계 (권장 순서)
1. **VGA 출력 테스트**: 컬러바 출력으로 타이밍 검증.
2. **OV7670 SCCB 초기화**: 레지스터 write 확인 (LED/ILA로 상태 확인).
3. **카메라 캡처 확인**: 프레임버퍼에 저장 후 VGA에 표시.
4. **전처리 파이프라인**: ROI/28x28/이진화 결과를 VGA 우측에 표시.
5. **MNIST 모델 학습(PC)**: Python으로 소형 MLP 학습 후 INT8 가중치 추출.
6. **가중치 ROM 생성**: `.mem/.hex`로 변환해 FPGA에 포함.
7. **추론 모듈 통합**: 버튼으로 추론 트리거, 7-seg/VGA에 결과 표시.
8. **튜닝**: 임계값, 조명, ROI 크기, 추론 주기 조정.

### 5.8 Basys3 검증 체크리스트
- [ ] VGA 컬러바 정상
- [ ] OV7670 XCLK/SCCB 동작
- [ ] 프레임 깨짐 없음 (PCLK CDC 처리)
- [ ] 28x28 전처리 영상이 숫자 형태로 보임
- [ ] 추론 결과가 7-seg/화면에 표시됨
- [ ] 동일 숫자에 대해 반복 추론 안정성 확인

---

## 6. 프로젝트 B: Zybo Z-7020 + OV7670 + HDMI + MNIST

### 6.1 목표 사양
- 입력: OV7670 QVGA/QQVGA
- 출력: HDMI 720p 또는 1080p(보드/클럭 여유에 맞춤, 720p 권장)
- 처리: PL에서 영상 캡처/전처리, PS에서 MNIST 추론(또는 PL 가속)
- 표시: HDMI에 카메라 영상 + 28x28 ROI + 예측값/확률 오버레이

### 6.2 시스템 아키텍처 (권장)
```text
[PL]
OV7670 Capture -> Video In -> AXI VDMA -> DDR(Frame Buffer) -> AXI VDMA -> HDMI Out
                     |
                     +-> Preprocess(28x28 ROI) -> AXI BRAM/AXI GPIO/AXI-Stream

[PS]
DDR frame / 28x28 buffer 읽기 -> MNIST inference (fixed-point C) -> 결과 레지스터 쓰기

[HDMI Overlay]
예측 숫자/박스/텍스트를 PL overlay 또는 PS가 그린 프레임에 반영
```

### 6.3 HDMI 출력 방식
- Zybo 계열은 TMDS 출력 핀을 사용하므로 **RGB -> TMDS 인코딩**이 필요.
- Vivado에서 일반적으로:
  - **Video Timing Controller (VTC)**
  - **AXI4-Stream to Video Out**
  - **AXI VDMA**
  - **rgb2dvi (Digilent IP)** 또는 동등 TMDS 인코더
- 해상도는 1280x720@60(74.25MHz pixel clock) 또는 640x480@60(25MHz)부터 시작 권장.

### 6.4 Zybo 소스/구성 (권장)
```text
zybo_ov7670_hdmi_mnist/
  hw/
    vivado/
      bd_design.tcl
      constraints/zybo_z7_ov7670_hdmi.xdc
    ip/
      ov7670_capture_v1_0/
      preprocess_28x28_v1_0/
  sw/
    vitis/
      mnist_app/
        main.c
        mnist_model.h
        mnist_weights_int8.h
        preprocess.c
        display_overlay.c
  python/
    train_mnist_mlp.py
    export_weights_c_header.py
  README.md
```

### 6.5 PS 측 추론 코드 (C 스켈레톤)
```c
// main.c (개념 스켈레톤)
#include <stdint.h>
#include "mnist_weights_int8.h" // w1,b1,w2,b2 등

static int32_t relu(int32_t x) { return x > 0 ? x : 0; }

int mnist_predict(const uint8_t *img784) {
    static int32_t h1[32];
    for (int i = 0; i < 32; i++) {
        int32_t acc = b1[i];
        for (int j = 0; j < 784; j++) {
            acc += (int32_t)w1[i][j] * (int32_t)img784[j]; // 0~255
        }
        h1[i] = relu(acc);
    }

    int best = 0;
    int32_t best_score = INT32_MIN;
    for (int k = 0; k < 10; k++) {
        int32_t acc = b2[k];
        for (int i = 0; i < 32; i++) {
            acc += (int32_t)w2[k][i] * h1[i];
        }
        if (acc > best_score) { best_score = acc; best = k; }
    }
    return best;
}

int main(void) {
    // 1) init video pipeline / camera
    // 2) read 28x28 ROI buffer (from BRAM or DDR)
    // 3) run mnist_predict()
    // 4) draw result to overlay/register
    while (1) { }
}
```

### 6.6 Zybo 작업 단계 (권장 순서)
1. **HDMI 출력 테스트**: VTC + Test Pattern + rgb2dvi로 컬러바 출력.
2. **DDR/VDMA 파이프라인 구성**: 프레임버퍼 읽기/쓰기 확인.
3. **OV7670 캡처 IP 연동**: 카메라 영상을 DDR에 저장 후 HDMI 출력.
4. **전처리 IP 또는 PS 전처리 구현**: 28x28 버퍼 생성 및 시각화.
5. **MNIST 추론(PS)**: C fixed-point 모델 탑재, UART로 예측 로그 출력.
6. **HDMI 오버레이**: 예측 숫자/신뢰도/ROI 박스 표시.
7. **성능 개선**: 프레임당 추론 횟수 조절, ROI 추적, 임계값 튜닝.

### 6.7 Zybo 검증 체크리스트
- [ ] HDMI 컬러바/테스트패턴 출력
- [ ] VDMA 프레임버퍼 정상
- [ ] OV7670 영상이 HDMI에 표시
- [ ] 28x28 ROI 버퍼 값 확인 (UART dump)
- [ ] PS 추론 결과가 UART/HDMI에 표시
- [ ] 실시간 프레임 드랍/지연 허용 범위 확인

---

## 7. MNIST 모델 준비 (공통, PC에서 수행)

### 7.1 권장 학습/변환 절차
1. Python(PyTorch/TensorFlow)에서 소형 MLP 학습 (입력 28x28, 출력 10)
2. 정규화 방식 고정 (예: 0~255 uint8 또는 0~1 스케일)
3. 가중치 양자화(INT8/INT16)
4. 내보내기:
   - Basys3용: `.mem/.hex` (Verilog ROM)
   - Zybo용: `.h` C 배열

### 7.2 학습/내보내기 스크립트 스켈레톤
```python
# python/export_weights_hex.py (개념)
import numpy as np

def export_hex(arr, path):
    flat = arr.flatten().astype(np.int16)
    with open(path, 'w') as f:
        for v in flat:
            f.write(f"{(v & 0xFFFF):04X}\n")

# w1, b1, w2, b2를 학습 결과에서 로드한 뒤 export
```

### 7.3 모델 크기 가이드
- `784x32 + 32x10` 가중치 수 = 25,408 + 320 = 25,728
- INT8 기준 약 25KB 수준(바이어스 제외) -> Basys3 BRAM에 빡빡할 수 있으나 가능성 있음(구성 최적화 필요)
- Basys3가 부담되면 `784x16 + 16x10`로 축소 권장

---

## 8. 공통 디버깅 전략
- **카메라가 안 나올 때**: XCLK 주파수, PWDN/RESET 극성, SCCB 주소(0x42/0x43), PCLK 샘플링 엣지 확인.
- **색이 이상할 때**: RGB565 바이트 순서(byte swap) 확인.
- **프레임이 찢길 때**: PCLK 도메인과 VGA/HDMI 도메인 CDC(비동기 FIFO) 적용.
- **MNIST 인식률이 낮을 때**: ROI 고정, 배경 단순화, 이진화 임계값 조정, 학습 데이터 전처리와 FPGA 전처리 일치.
- **타이밍 실패(Basys3)**: 곱셈기 병렬도 축소, 추론 FSM 직렬화, 클럭 분리.

---

## 9. 추천 작업 일정 (2트랙)

### A. Basys3 트랙 (예: 2~4주)
- 1주차: VGA 컬러바 + OV7670 SCCB/캡처
- 2주차: 프레임 표시 + 28x28 전처리
- 3주차: MLP 학습/양자화/ROM 탑재
- 4주차: 통합/튜닝/데모

### B. Zybo 트랙 (예: 2~4주)
- 1주차: HDMI 출력 + VDMA/DDR 파이프라인
- 2주차: OV7670 캡처 연동
- 3주차: PS 추론(C) + 28x28 전처리
- 4주차: 오버레이/성능 튜닝/데모

---

## 10. 참고 자료 (관련 소스/문서)

### 보드/플랫폼
- Digilent Basys 3 Reference: https://digilent.com/reference/programmable-logic/basys-3/start
- Digilent Zybo Z7 Reference: https://digilent.com/reference/programmable-logic/zybo-z7/start
- Digilent Vivado Library (rgb2dvi, video IP 등): https://github.com/Digilent/vivado-library

### Xilinx/AMD 문서
- Zynq-7000 Technical Reference Manual (UG585): https://docs.amd.com/r/en-US/ug585-zynq-7000-SoC-TRM
- AXI VDMA Product Guide (PG020): https://docs.amd.com/r/en-US/pg020_axi_vdma
- Video Timing Controller (PG016): https://docs.amd.com/r/en-US/pg016_v_tc
- Vivado Design Suite User Guide (UG910): https://docs.amd.com/r/en-US/ug910-vivado-getting-started

### 카메라(OV7670) / MNIST
- OV7670 datasheet (미러): https://web.mit.edu/6.111/www/f2016/tools/OV7670_2006.pdf
- MNIST dataset: http://yann.lecun.com/exdb/mnist/
- PyTorch docs: https://pytorch.org/docs/stable/index.html
- TensorFlow Lite post-training quantization: https://www.tensorflow.org/lite/performance/post_training_quantization

### 구현 참고 검색 키워드
- `Basys3 OV7670 VGA Verilog`
- `Zybo Z7 OV7670 HDMI VDMA rgb2dvi`
- `FPGA MNIST MLP verilog quantized`
- `OV7670 SCCB Verilog controller`

---

## 11. 최종 산출물(제출/포트폴리오) 권장 구성
- 소스코드 (PL RTL, XDC, PS C, Python 학습 스크립트)
- 블록 다이어그램 (카메라/버퍼/전처리/추론/디스플레이)
- 리소스 사용량 보고서 (LUT/FF/BRAM/DSP, 타이밍)
- 데모 영상 (카메라 입력 -> 전처리 -> 예측 결과)
- 실험 결과표 (조명/임계값/모델 크기별 정확도)

---

## 12. 바로 시작용 최소 목표 (MVP)
- **Basys3 MVP**: OV7670 영상 VGA 표시 + 버튼 누르면 현재 ROI의 28x28 캡처 + PC에서 미리 계산한 가중치 기반 0/1 분류부터 성공
- **Zybo MVP**: OV7670 영상 HDMI 표시 + PS에서 28x28 버퍼 읽어 UART로 MNIST 예측 출력

MVP를 먼저 완성한 뒤, 정확도/속도/오버레이/UI를 단계적으로 확장하는 것을 권장.
