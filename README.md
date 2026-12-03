# Post-CMP 웨이퍼 결함 검사 및 자동 세정 시스템
**Wafer Inspection and Automated Slurry Cleaning System (Capstone Design — Team 2021)**

반도체 Post-CMP 공정의 **슬러리 마스킹(Slurry Masking)** 문제를 모사하여, 1차 비전 검사·적응형 세정 후 2차 HSV 컬러 비전으로 숨겨진 물리 결함(마이크로 스크래치, 채터 마크, 복합 오염)을 식별하고 이전 공정 설비 점검 조치까지 역추적하는 자동화 장비 제어 코드입니다.

---

## 파일 구성
- `full_test_final_Ver2_arduino.ino`: Arduino Mega 2560 메인 제어 펌웨어
  - X축 NEMA 17 스텝모터(A4988) 펄스 추적 및 3,867스텝 절대 영점 복귀(`smartRecovery`)
  - Z축 세정 상판 L298N 좌/우 독립 구동 및 리밋 스위치 연동 오토레벨링(`autoLevelingDownTracked`)
  - 이중 접점(1a1b) HW 비상정지(50ms 디바운싱) 및 SW 비상정지(`[Z]`/`[W]`) Failsafe 동결·복구
  - 그리퍼 상승/하강 시간 누적 추적 및 중력 보정 계수(`0.8`) 적용 복귀
  - Hold-to-Jog 수동 제어 모드(`M`) 및 일시정지/재개(`S`/`C`)
- `full_test_final_Ver3_python.py`: PC 상위 PyQt5 머신비전 HMI 및 시리얼 통신 마스터
  - **1차 오염도 측정 모드:** CLAHE 명암 보정(`clipLimit=2.0`) + 흑백 이진화 + 모폴로지 Open 노이즈 제거
  - **2차 결함 패턴 분석 모드:** HSV 적색 필터 + 모폴로지 Close(`6px`)·Open(`1px`)
  - **3대 결함 자동 분류 및 설비 역추적 피드백:**
    - 채터 마크(유효 윤곽선 4개 이상) → 설비 진동 점검, 컨디셔너 디스크 교체 및 RPM 재보정
    - 마이크로 스크래치(최소 외접 사각형 종횡비 3.0 이상) → 연마 패드 컨디셔닝 강화 및 슬러리 필터 즉시 교체
    - 비정형 복합 오염 → 세정 브러쉬 마모도 점검 및 린스 노즐 압력 최적화

---

## 주요 하드웨어 구성
- **Controller & Vision:** Arduino Mega 2560, Logitech C270, PC (Python 3 / PyQt5 / OpenCV, 9600 bps)
- **Actuators:** NEMA 17 스텝모터 + A4988 + T8 리드스크류(X축), 타미야 기어드 모터 + 듀얼 랙앤피니언(Z축 세정 상판·적재 그리퍼), DC 기어드 모터 + 극세사 패드(브러쉬), L298N × 2
- **Safety & Sensors:** 리밋 스위치 × 4 (D22, D24, D26, D52), 이중 접점(NC 전원 물리 차단 + NO D28 신호) HW 비상정지 스위치

---

## 주요 검증 결과
- **세정 성능:** 초기 오염 면적 `9.6%` → 2단계 세정 1회 후 `1.8%` (`81.3%` 저감, 합격 기준 `5.0%` 미만 `[PASS]`)
- **결함 진단:** 슬러리 제거 후 하부 스크래치(`0.9%`) 및 채터 마크(`1.1%`) 패턴 자동 분류 및 배출
- **안전 제어:** 이중 접점 HW E-Stop + 50ms 노이즈 방어 + 3,867스텝 절대 영점 복귀 구현

---

## 실행 환경 (Python)
```bash
pip install opencv-python numpy pyserial PyQt5
python full_test_final_Ver3_python.py
```
> 실행 전 코드 상단의 `COM_PORT`와 `CAMERA_INDEX`를 현재 PC 환경에 맞게 설정하세요.
