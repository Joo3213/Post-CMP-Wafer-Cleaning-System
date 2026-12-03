import sys
import cv2
import numpy as np
import serial
import time
from PyQt5.QtWidgets import *
from PyQt5.QtGui import QImage, QPixmap, QFont
from PyQt5.QtCore import QTimer, Qt

# ==========================================================
# ★★★ [최종 마스터] AI 비전 & 아두이노 종합 제어판 ★★★
# ==========================================================

# 🔌 [1] 하드웨어 통신 설정
COM_PORT = 'COM3'            # [아두이노 포트] 장치 관리자에서 확인 후 수정하세요.
BAUD_RATE = 9600             # [통신 속도] 아두이노와 동일하게 맞춥니다.
CAMERA_INDEX = 2             # [웹캠 번호] 화면이 안 나오면 0(내장) 또는 1(외장)로 변경해 보세요.

# 🖥️ [1-1] GUI UI/UX 설정
LOG_FONT_SIZE = 25           # 🌟 [로그창 글자 크기] 가시성이 떨어지면 16, 18 등 숫자를 높이세요.
DESIRED_ROI_SIZE = 230       # [검사 구역 크기] 
                             # 🔺 높이면: 화면 가장자리 주변부까지 검사하지만 불필요한 배경이 잡힐 위험 증가.
                             # 🔻 낮추면: 화면 중앙의 좁고 정밀한 핵심 영역만 집중 검사.

# ==========================================================
# 🧽 [모드 1 전용] 오염도 측정 모드 파라미터 (접두사: POL_)
# 💡 이 구역의 설정은 '적색 불량 분석 모드'에 단 1%도 영향을 주지 않습니다.
# ==========================================================
POL_SHADOW_CLIP_LIMIT = 2.0  # 💡 [신규: 그림자 보정력] 조명 불균형 및 그림자 상쇄 (CLAHE 알고리즘 적용).
                             # 🔺 높이면: 그림자진 어두운 부분의 밝기 차이를 강제로 보정하여 그림자를 없앰 (단, 과하면 노이즈 증폭).
                             # 🔻 낮추면: 보정력이 약해짐. 0.0으로 설정 시 아예 그림자 보정을 끄고 원본을 사용함.
                             
POL_THRESHOLD_VALUE = 100     # [명암 이진화 판독 기준선] 0~255 사이.
                             # 🔺 높이면: 기준이 널널해져서 아주 약간만 어두워도(그림자 등) 오염으로 과다 인식함.
                             # 🔻 낮추면: 기준이 깐깐해져서 완전히 까맣고 진한 진짜 오염만 걸러냄.
                             
POL_MIN_NOISE_THICKNESS = 4  # [흑백 오염 지우개 굵기] 픽셀 단위. 형태학적 열기(Open).
                             # 🔺 높이면: 굵은 웨이퍼 정상 격자선이나 제법 큰 먼지도 정상으로 간주해 지워버림.
                             # 🔻 낮추면: 아주 얇은 실선만 지우고, 자잘한 미세 오염을 전부 불량으로 잡아냄.

# [오염도 합격/불합격 및 세정 단계 기준점]
POL_PASS_CRITERIA = 5        # 이 수치(%) 미만이면 깨끗하다고 판단하여 배출(PASS)
POL_LV1_MAX = 7.0            # 이 수치 미만이면 1단계 가벼운 세정
POL_LV2_MAX = 9.0           # 이 수치 미만이면 2단계 세정 / 그 이상은 3단계 심층 세정
POL_MAX_RECLEAN = 1          # 이 횟수만큼 씻어도 불합격이면 세정 포기 후 '불량 패턴 분석(적색)' 모드로 전환


# ==========================================================
# 🔴 [모드 2 전용] 불량 패턴 분석 모드 파라미터 (접두사: DEF_)
# 💡 이 구역의 설정은 '흑백 오염도 측정 모드'에 단 1%도 영향을 주지 않습니다.
# ==========================================================
DEF_RED_S_MIN = 70           # [적색 채도(진함) 하한선] 0~255 사이.
                             # 🔺 높이면: 물 빠진 연한 빨간색은 무시하고, 아주 새빨간 색만 마커로 인정함.
                             # 🔻 낮추면: 연한 핑크빛이나 주황빛이 도는 펜자국도 빨간 마커로 널널하게 인정함.

DEF_RED_V_MIN = 55           # [적색 명도(밝기) 하한선] 0~255 사이.
                             # 🔺 높이면: 빛을 잘 받아서 쨍하고 밝은 빨간색만 인식함.
                             # 🔻 낮추면: 그림자가 져서 칙칙하고 어두운 빨간색도 정상 마커로 읽어냄.

DEF_SCRATCH_CONNECT_GAP = 6  # [적색 스크래치 이어붙이기 본드] 픽셀 단위. 형태학적 닫기(Close).
                             # 🔺 높이면: 점선처럼 뚝뚝 끊어져 있는 펜 자국들을 억지로 이어붙여 하나의 긴 스크래치로 합침.
                             # 🔻 낮추면: 이어주는 힘이 약해져서 각각의 파편(채터마크)으로 독립 인식함.

DEF_RED_LINE_THICKNESS = 1   # [적색 노이즈 지우개 굵기] 픽셀 단위. 형태학적 열기(Open).
                             # 🔺 높이면: 빨간 마커 옆에 번진 얇은 찌꺼기 잉크나 빛 번짐을 싹 지워버림.
                             # 🔻 낮추면: 아주 얇게 그어놓은 마커 선도 지우지 않고 그대로 보존함.

# [AI 불량 패턴 판정 기준점]
DEF_MIN_AREA = 15            # 불량 덩어리의 최소 픽셀 면적 (이보다 작으면 단순 카메라 노이즈로 보고 무시)
DEF_SCRATCH_RATIO = 3.0      # 결함 덩어리의 가로/세로 비율 (이 수치배만큼 길쭉하면 스크래치로 판정)
DEF_CHATTER_COUNT = 4        # 흩어진 결함 조각이 이 개수 이상 모여있으면 채터마크로 판정
# ==========================================================

class CMPInspectionApp_AI(QWidget):
    def __init__(self):
        super().__init__()
        self.reclean_count = 0
        self.system_state = "READY"
        self.pollution_rate = 0.0
        self.binary_frame = None
        self.current_defect_mask = None 
        self.current_roi_size = DESIRED_ROI_SIZE
        
        self.sw_estop_active = False 

        self.ser = None
        try:
            self.ser = serial.Serial(COM_PORT, BAUD_RATE, timeout=1)
            time.sleep(2) 
            self.ser.reset_input_buffer()
        except Exception as e:
            print(f"[Serial Error] {e}") 

        self.cap = cv2.VideoCapture(CAMERA_INDEX, cv2.CAP_DSHOW)
        if not self.cap.isOpened():
            print(f"🚨 에러: {CAMERA_INDEX}번 카메라를 열 수 없습니다.")
            
        self.initUI()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_system)
        self.timer.start(30)
        
        self.log_msg("[통합 비전 마스터] 적색 패턴 조기 감지 및 하드웨어 노이즈 필터링 연동 완료!")

    def initUI(self):
        self.setWindowTitle('AI Vision System (Auto-Leveling & Defect Analyzer)')
        # 💡 창 크기 확장: 전체적으로 시원한 비율 확보
        self.setGeometry(100, 100, 1400, 900) 
        self.setStyleSheet("background-color: #2b2b2b; color: white;")

        main_layout = QHBoxLayout()
        vision_layout = QVBoxLayout()
        
        self.cam_label = QLabel("Camera Feed")
        self.cam_label.setAlignment(Qt.AlignCenter)
        self.cam_label.setStyleSheet("border: 2px solid #555; background-color: black;")
        # 💡 카메라 화면 크기 대폭 확장 (640x480 -> 800x600)
        self.cam_label.setFixedSize(800, 600) 
        
        self.bin_label = QLabel("Binary Feed")
        self.bin_label.setAlignment(Qt.AlignCenter)
        self.bin_label.setStyleSheet("border: 2px solid #555; background-color: black;")
        # 💡 이진화 화면 크기도 비례해서 확장 (300x300 -> 400x400)
        self.bin_label.setFixedSize(400, 400) 
        
        vision_layout.addWidget(QLabel("<b>Live Camera Feed (원본 영상)</b>"))
        vision_layout.addWidget(self.cam_label)
        self.lbl_bin_title = QLabel("<b>AI Processed (명암 분석 필터 - 오염도 측정 모드)</b>")
        vision_layout.addWidget(self.lbl_bin_title)
        vision_layout.addWidget(self.bin_label)
        
        control_layout = QVBoxLayout()
        self.lbl_state = QLabel("Status: READY")
        self.lbl_state.setFont(QFont("Arial", 20, QFont.Bold))
        self.lbl_state.setStyleSheet("color: #00FF00;")
        
        self.lbl_pollution = QLabel("Detected Rate: 0.0 %")
        self.lbl_pollution.setFont(QFont("Arial", 16, QFont.Bold))
        self.lbl_pollution.setStyleSheet("color: #00BCD4;")
        
        self.lbl_reclean = QLabel(f"Re-clean: 0 / {POL_MAX_RECLEAN}")
        self.lbl_reclean.setFont(QFont("Arial", 16))

        control_layout.addWidget(self.lbl_state)
        control_layout.addWidget(self.lbl_pollution)
        control_layout.addWidget(self.lbl_reclean)
        control_layout.addSpacing(20)

        self.btn_estop = QPushButton("🚨 SW 비상정지 [Z]")
        self.btn_estop.setFocusPolicy(Qt.NoFocus)
        self.btn_estop.setMinimumHeight(60)
        self.btn_estop.setStyleSheet("background-color: #FF0000; color: white; font-size: 18px; font-weight: bold; border: 2px solid white;")
        self.btn_estop.clicked.connect(self.toggle_software_estop)
        control_layout.addWidget(self.btn_estop)

        self.btn_scan = QPushButton("스캔 및 시퀀스 시작 [Enter]")
        self.btn_scan.setFocusPolicy(Qt.NoFocus)
        self.btn_scan.setMinimumHeight(60)
        self.btn_scan.setStyleSheet("background-color: #0052cc; font-size: 16px; font-weight: bold;")
        self.btn_scan.clicked.connect(self.on_scan_clicked)

        self.btn_pause = QPushButton("일시 정지 [S]")
        self.btn_pause.setFocusPolicy(Qt.NoFocus)
        self.btn_pause.setMinimumHeight(50)
        self.btn_pause.setStyleSheet("background-color: #cc8800; font-size: 14px;")
        self.btn_pause.clicked.connect(self.on_pause_clicked)

        self.btn_resume = QPushButton("작업 재개 [C]")
        self.btn_resume.setFocusPolicy(Qt.NoFocus)
        self.btn_resume.setMinimumHeight(50)
        self.btn_resume.setStyleSheet("background-color: #00802b; font-size: 14px;")
        self.btn_resume.clicked.connect(self.on_resume_clicked)

        self.btn_reset = QPushButton("시퀀스 강제 파기 [X]")
        self.btn_reset.setFocusPolicy(Qt.NoFocus)
        self.btn_reset.setMinimumHeight(50)
        self.btn_reset.setStyleSheet("background-color: #cc0000; font-size: 14px; font-weight: bold;")
        self.btn_reset.clicked.connect(self.on_reset_clicked)

        control_layout.addWidget(self.btn_scan)
        control_layout.addWidget(self.btn_pause)
        control_layout.addWidget(self.btn_resume)
        control_layout.addWidget(self.btn_reset)
        
        help_lbl = QLabel("※ 조그진입:'M' | 영점탈출:'Q' | SW정지:'Z' | 해제:'W'")
        help_lbl.setStyleSheet("color: #aaaaaa; font-size: 12px;")
        control_layout.addWidget(help_lbl)
        control_layout.addSpacing(10)

        self.log_window = QTextEdit()
        self.log_window.setReadOnly(True)
        self.log_window.setFocusPolicy(Qt.NoFocus)
        self.log_window.setStyleSheet(f"background-color: #1e1e1e; color: #00FF00; font-family: Consolas; font-size: {LOG_FONT_SIZE}px; border: 1px solid #555;")
        control_layout.addWidget(QLabel("<b>System Log & AI Report</b>"))
        control_layout.addWidget(self.log_window)

        # 💡 좌측(카메라 화면부)과 우측(컨트롤 화면부)의 레이아웃 비율 재조정
        main_layout.addLayout(vision_layout, stretch=3)
        main_layout.addLayout(control_layout, stretch=1)
        self.setLayout(main_layout)

        self.setFocusPolicy(Qt.StrongFocus)
        self.setFocus()

    def update_system(self):
        if not self.cap.isOpened(): return
        ret, frame = self.cap.read()
        if not ret: return

        frame = cv2.flip(frame, 1)

        h, w = frame.shape[:2]
        c_roi = min(self.current_roi_size, min(h // 2, w // 2))
        roi_y1, roi_y2 = (h // 2) - c_roi, (h // 2) + c_roi
        roi_x1, roi_x2 = (w // 2) - c_roi, (w // 2) + c_roi
        
        cv2.rectangle(frame, (roi_x1, roi_y1), (roi_x2, roi_y2), (0, 255, 0), 2)
        roi = frame[roi_y1:roi_y2, roi_x1:roi_x2]

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        if POL_SHADOW_CLIP_LIMIT > 0:
            clahe = cv2.createCLAHE(clipLimit=POL_SHADOW_CLIP_LIMIT, tileGridSize=(8, 8))
            gray = clahe.apply(gray)
            
        _, raw_binary = cv2.threshold(gray, POL_THRESHOLD_VALUE, 255, cv2.THRESH_BINARY_INV)
        bw_kernel = np.ones((POL_MIN_NOISE_THICKNESS, POL_MIN_NOISE_THICKNESS), np.uint8)
        pollution_mask = cv2.morphologyEx(raw_binary, cv2.MORPH_OPEN, bw_kernel)

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        lower_red1 = np.array([0, DEF_RED_S_MIN, DEF_RED_V_MIN])
        upper_red1 = np.array([15, 255, 255])
        lower_red2 = np.array([165, DEF_RED_S_MIN, DEF_RED_V_MIN])
        upper_red2 = np.array([180, 255, 255])
        
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        red_mask_raw = cv2.bitwise_or(mask1, mask2)
        
        close_kernel = np.ones((DEF_SCRATCH_CONNECT_GAP, DEF_SCRATCH_CONNECT_GAP), np.uint8)
        red_mask_closed = cv2.morphologyEx(red_mask_raw, cv2.MORPH_CLOSE, close_kernel)
        red_kernel = np.ones((DEF_RED_LINE_THICKNESS, DEF_RED_LINE_THICKNESS), np.uint8)
        defect_mask = cv2.morphologyEx(red_mask_closed, cv2.MORPH_OPEN, red_kernel)

        self.current_defect_mask = defect_mask

        if self.reclean_count >= POL_MAX_RECLEAN:
            self.binary_frame = defect_mask
            self.lbl_bin_title.setText("<b>AI Processed (🔍 불량 패턴 전용 필터 - 패턴 분석 모드)</b>")
            self.lbl_bin_title.setStyleSheet("color: #FF5252;")
        else:
            self.binary_frame = pollution_mask
            self.lbl_bin_title.setText("<b>AI Processed (명암 분석 필터 - 오염도 측정 모드)</b>")
            self.lbl_bin_title.setStyleSheet("color: white;")

        total_pixels = self.binary_frame.shape[0] * self.binary_frame.shape[1]
        defect_pixels = cv2.countNonZero(self.binary_frame)
        self.pollution_rate = (defect_pixels / total_pixels) * 100

        self.display_image(self.cam_label, frame, is_rgb=True)
        self.display_image(self.bin_label, self.binary_frame, is_rgb=False)

        if self.ser and self.ser.in_waiting > 0:
            msg = self.ser.readline().decode('utf-8', errors='ignore').strip()
            if msg:
                if not msg.startswith(">>") and not msg.startswith("🛑"):
                    self.log_msg(f"[Arduino] {msg}")
                
                if msg.strip() == "[HW_ESTOP]":
                    self.system_state = "E-STOP"
                    self.sw_estop_active = True 
                    self.log_msg("🚨 [물리 H/W] 비상정지 작동! 기계 동결 (노이즈 방어 적용)")
                    self.btn_estop.setText("🔒 H/W 정지됨")
                    self.btn_estop.setStyleSheet("background-color: #555555; color: white; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(False)
                
                elif msg.strip() == "[HW_ESTOP_RELEASED]":
                    self.log_msg("🔓 [물리 H/W] 스위치 해제 감지됨. S/W 잠금 해제[W]를 눌러 복귀하십시오.")
                    self.btn_estop.setText("✅ 비상정지 해제 [W]")
                    self.btn_estop.setStyleSheet("background-color: #00FF00; color: black; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(True)
                
                elif msg.strip() == "[SW_ESTOP]":
                    self.system_state = "E-STOP"
                    self.sw_estop_active = True
                    self.log_msg("🚨 [소프트웨어] 비상정지 작동. 기계 동결.")
                    self.btn_estop.setText("✅ 비상정지 해제 [W]")
                    self.btn_estop.setStyleSheet("background-color: #00FF00; color: black; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(True)

                elif msg.strip() == "[HW_ESTOP_ACTIVE]":
                    self.log_msg("⚠️ [경고] H/W 물리 스위치가 아직 잠겨있어 스마트 복귀가 불가합니다!")
                    self.btn_estop.setText("🔒 H/W 정지됨")
                    self.btn_estop.setStyleSheet("background-color: #555555; color: white; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(False)

                elif msg.strip() == "[RECOVERY_DONE]":
                    self.system_state = "READY"
                    self.reclean_count = 0
                    self.sw_estop_active = False
                    self.log_msg("✅ 스마트 초기화 성공! 0점(검사부 중앙)에 안전하게 안착했습니다.")
                    self.btn_estop.setText("🚨 SW 비상정지 [Z]")
                    self.btn_estop.setStyleSheet("background-color: #FF0000; color: white; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(True)

                elif msg.strip() == "[LIMIT_HIT_DURING_RECOVERY]":
                    self.system_state = "MANUAL"
                    self.sw_estop_active = False
                    self.btn_estop.setText("🚨 SW 비상정지 [Z]")
                    self.btn_estop.setStyleSheet("background-color: #FF0000; color: white; font-size: 18px; font-weight: bold; border: 2px solid white;")
                    self.btn_estop.setEnabled(True)
                    self.log_msg("🚨 [치명적 탈조 감지] 복귀 중 우측 리밋 센서에 도달했습니다! 기계의 0점을 상실했습니다.")
                    self.log_msg("➔ 방향키(L/R)를 조작하여 운송대를 중앙 검사부로 직접 이동시킨 후, 'Q'를 눌러 0점을 수동으로 재설정하십시오.")

                elif "CLEAN_DONE" in msg:
                    self.system_state = "READY"
                elif "ALL_DONE" in msg or "안전 탈출" in msg:
                    self.system_state = "READY"
                    self.reclean_count = 0  

        self.lbl_pollution.setText(f"Detected Area: {self.pollution_rate:.1f} %")
        self.lbl_reclean.setText(f"Re-clean: {self.reclean_count} / {POL_MAX_RECLEAN}")
        self.lbl_state.setText(f"Status: {self.system_state}")
        
        if self.system_state == "READY":
            self.lbl_state.setStyleSheet("color: #00FF00;")
            self.btn_scan.setEnabled(True)
            self.btn_reset.setEnabled(True)
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(False)
        elif self.system_state == "MANUAL":
            self.lbl_state.setStyleSheet("color: #E040FB;")
            self.btn_scan.setEnabled(False)   
            self.btn_reset.setEnabled(False)  
            self.btn_pause.setEnabled(False)
            self.btn_resume.setEnabled(False)
        elif self.system_state == "E-STOP":
            self.lbl_state.setStyleSheet("color: #FF0000;") 
            self.btn_scan.setEnabled(False)
            self.btn_resume.setEnabled(False)
            self.btn_pause.setEnabled(False)
            self.btn_reset.setEnabled(False)
        else:
            self.lbl_state.setStyleSheet("color: #FFA500;")
            self.btn_scan.setEnabled(False)
            self.btn_reset.setEnabled(True) 
            if self.system_state == "BUSY":
                self.btn_pause.setEnabled(True)
                self.btn_resume.setEnabled(False)
            elif self.system_state == "PAUSED":
                self.btn_pause.setEnabled(False)
                self.btn_resume.setEnabled(True)

        QApplication.processEvents()

        if not self.hasFocus():
            self.setFocus()

    def toggle_software_estop(self):
        if self.system_state == "E-STOP":
            if not self.btn_estop.isEnabled(): return 
            self.safe_serial_write(b'W')
            self.log_msg("🔄 [SW] 비상정지 해제. 앱솔루트 스마트 복귀를 시도합니다...")
            self.btn_estop.setEnabled(False) 
        else:
            self.safe_serial_write(b'Z')
            self.log_msg("🚨 [SW] 소프트웨어 비상정지 명령 송신")
            self.sw_estop_active = True

    def keyPressEvent(self, event):
        if event.isAutoRepeat(): return 
        key = event.key()
        text = event.text().upper()

        kr_to_en = {'ㅣ':'L', 'ㄱ':'R', 'ㅕ':'U', 'ㅇ':'D', 'ㅑ':'I', 'ㅏ':'K', 'ㅔ':'P', 'ㅂ':'Q', 'ㅋ':'Z', 'ㅈ':'W', 'ㅌ':'X', 'ㄴ':'S', 'ㅊ':'C', 'ㅡ':'M'}
        if text in kr_to_en:
            text = kr_to_en[text]

        if (key == Qt.Key_Z or text == 'Z') and not self.sw_estop_active:
            if self.btn_estop.isEnabled(): self.toggle_software_estop()
            return
        elif (key == Qt.Key_W or text == 'W') and self.sw_estop_active:
            if self.btn_estop.isEnabled(): self.toggle_software_estop()
            return
        
        if self.system_state == "E-STOP":
            return
            
        if (key == Qt.Key_Return or key == Qt.Key_Enter) and self.system_state == "READY": 
            self.on_scan_clicked()
            return
        elif key == Qt.Key_Escape: 
            self.close()
            return

        if (key == Qt.Key_M or text == 'M') and self.system_state == "READY" and self.ser:
            self.safe_serial_write(b'M')
            self.system_state = "MANUAL"
            self.log_msg("\n┏━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┓")
            self.log_msg("┃ 🛠️  [수동 제어 (Jog) 모드] Hold-to-Jog 가동! ┃")
            self.log_msg("┣━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┫")
            self.log_msg("┃ 🔹 [운송대]   'L' : 좌측  | 'R' : 우측      ┃")
            self.log_msg("┃ 🔹 [세정상판] 'U' : 상승  | 'D' : 하강      ┃")
            self.log_msg("┃ 🔹 [그리퍼]   'I' : 상승  | 'K' : 하강      ┃")
            self.log_msg("┃ ⚙️ [독립 미세] 1, 2 (좌측) | 3, 4 (우측)   ┃")
            self.log_msg("┣━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┫")
            self.log_msg("┃ 💡 (키를 누르고 있을 때만 움직입니다)       ┃")
            self.log_msg("┃ 💡 [안전 탈출] 'Q' : 현재 위치 0점 저장!    ┃")
            self.log_msg("┗━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━┛\n")
            return
            
        if self.system_state == "MANUAL" and self.ser:
            cmd = None
            if key == Qt.Key_L or text == 'L': cmd = b'L'
            elif key == Qt.Key_R or text == 'R': cmd = b'R'
            elif key == Qt.Key_U or text == 'U': cmd = b'U'
            elif key == Qt.Key_D or text == 'D': cmd = b'D'
            elif key == Qt.Key_1 or text == '1': cmd = b'1'  
            elif key == Qt.Key_2 or text == '2': cmd = b'2'
            elif key == Qt.Key_3 or text == '3': cmd = b'3'  
            elif key == Qt.Key_4 or text == '4': cmd = b'4'
            elif key == Qt.Key_I or text == 'I': cmd = b'I'
            elif key == Qt.Key_K or text == 'K': cmd = b'K'
            elif key == Qt.Key_Q or text == 'Q':
                self.safe_serial_write(b'Q')
                self.system_state = "READY"
                self.reclean_count = 0
                return
                
            if cmd:
                self.safe_serial_write(cmd)
            return
                
        if (key == Qt.Key_X or text == 'X') and self.system_state != "MANUAL": self.on_reset_clicked() 
        elif (key == Qt.Key_S or text == 'S') and self.system_state == "BUSY": self.on_pause_clicked()
        elif (key == Qt.Key_C or text == 'C') and self.system_state == "PAUSED": self.on_resume_clicked()

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat(): return 
        key = event.key()
        text = event.text().upper()

        kr_to_en = {'ㅣ':'L', 'ㄱ':'R', 'ㅕ':'U', 'ㅇ':'D', 'ㅑ':'I', 'ㅏ':'K'}
        if text in kr_to_en:
            text = kr_to_en[text]

        if self.system_state == "MANUAL" and self.ser:
            move_keys = [Qt.Key_L, Qt.Key_R, Qt.Key_U, Qt.Key_D, Qt.Key_1, Qt.Key_2, Qt.Key_3, Qt.Key_4, Qt.Key_I, Qt.Key_K]
            move_texts = ['L', 'R', 'U', 'D', '1', '2', '3', '4', 'I', 'K']
            if key in move_keys or text in move_texts:
                self.safe_serial_write(b'P')

    def on_scan_clicked(self):
        if self.system_state != "READY": return
        self.log_msg(f"\n▶ 카메라 스캔 완료 | 감지 면적 비율: {self.pollution_rate:.1f}%")

        if self.reclean_count >= POL_MAX_RECLEAN:
            self.log_msg(" ➔ [AI 분석] 재세정 한계 도달. 3대 패턴 분류 로직을 실행합니다...")
            contours, _ = cv2.findContours(self.binary_frame, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            valid_contours = [cnt for cnt in contours if cv2.contourArea(cnt) > DEF_MIN_AREA] 
            
            f_title = "[비정형 복합 오염]"
            f_symp = "패턴이 없는 거대 덩어리 또는 다중 오염"
            f_cause = "슬러리 고착, 대량 파티클 혼입 또는 세정 불량 누적"
            f_action = "세정 브러쉬 마모도 점검 및 린스(Rinse) 노즐 압력 최적화"
            
            if len(valid_contours) >= DEF_CHATTER_COUNT:
                f_title = "[채터 마크]"
                f_symp = "일정한 간격을 두고 흩어진 점선 형태"
                f_cause = "기계적 진동, 연마 패드 편마모 또는 RPM 불안정"
                f_action = "설비 진동 점검, 컨디셔너 디스크 교체 및 RPM 재보정"
            elif len(valid_contours) > 0:
                rect = cv2.minAreaRect(max(valid_contours, key=cv2.contourArea))
                w, h = rect[1]
                aspect_ratio = max(w, h) / min(w, h) if min(w, h) > 0 else 1.0
                if aspect_ratio >= DEF_SCRATCH_RATIO:
                    f_title = "[마이크로 스크래치]"
                    f_symp = "종횡비가 길게 늘어진 선 형태의 표면 긁힘"
                    f_cause = "패드 경화 및 거대 응집 입자(Agglomeration) 마찰"
                    f_action = "연마 패드 컨디셔닝 강화 및 슬러리 필터 즉시 교체"

            self.log_msg("-----------------------------------------")
            self.log_msg(f" 🔍 [판정 결과] : {f_title}")
            self.log_msg(f" 🔹 [발현 증상] : {f_symp}")
            self.log_msg(f" 🔹 [예상 원인] : {f_cause}")
            self.log_msg(f" 🛠️ [조치 사항] : {f_action}")
            self.log_msg("-----------------------------------------")
            self.log_msg(" ➔ [시스템] 분석 완료. 불량품 폐기! 직선 운송대 적재함 배출 기동(E)")
            if self.ser: self.safe_serial_write(b'E')
            self.system_state = "BUSY"
            
        else:
            contours, _ = cv2.findContours(self.current_defect_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            valid_red_contours = [cnt for cnt in contours if cv2.contourArea(cnt) > DEF_MIN_AREA]
            has_red_defect = len(valid_red_contours) > 0

            if not has_red_defect and self.pollution_rate < POL_PASS_CRITERIA:
                self.log_msg("=> 멘트: [PASS] 웨이퍼 상태가 매우 깨끗합니다. 즉시 배출(E) 시퀀스로 넘어갑니다.")
                if self.ser: self.safe_serial_write(b'E')
                self.system_state = "BUSY"
            else:
                level = 1 if self.pollution_rate < POL_LV1_MAX else 2 if self.pollution_rate < POL_LV2_MAX else 3
                cmd = b'F' if level == 1 else b'G' if level == 2 else b'H'
                
                if has_red_defect:
                    self.log_msg(f"=> 멘트: [CLEANING] 🚨 불량 패턴(적색) 조기 식별됨! 강제 {level}단계 세정을 수행합니다.")
                else:
                    self.log_msg(f"=> 멘트: [CLEANING] 오염이 감지되었습니다. {level}단계 세정 시퀀스를 수행합니다.")
                    
                if self.ser: self.safe_serial_write(cmd)
                self.reclean_count += 1
                self.system_state = "BUSY"

    def on_pause_clicked(self):
        if self.system_state == "BUSY" and self.ser:
            self.safe_serial_write(b'S'); self.system_state = "PAUSED"; self.log_msg("🚨 시스템 일시 정지 전송")

    def on_resume_clicked(self):
        if self.system_state == "PAUSED" and self.ser:
            self.safe_serial_write(b'C'); self.system_state = "BUSY"; self.log_msg("▶ 시스템 재개 전송")

    def on_reset_clicked(self):
        if self.system_state == "READY": return
        if self.ser and self.system_state != "MANUAL":
            self.safe_serial_write(b'X'); self.system_state = "BUSY"
            self.log_msg("🚨 [강제 파기] 진행 중인 시퀀스를 파기하고 스마트 복귀를 시작합니다.")

    def safe_serial_write(self, data):
        try:
            if self.ser and self.ser.is_open:
                try: self.ser.write(data)
                except Exception as e: self.log_msg(f"⚠️ 송신 실패 (무시됨): {e}")
        except Exception as e: pass

    def log_msg(self, text):
        self.log_window.append(text)
        self.log_window.verticalScrollBar().setValue(self.log_window.verticalScrollBar().maximum())

    def display_image(self, label_widget, img, is_rgb=True):
        if is_rgb:
            img_rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            h, w, ch = img_rgb.shape
            bytes_per_line = ch * w
            qt_img = QImage(img_rgb.data, w, h, bytes_per_line, QImage.Format_RGB888)
        else:
            h, w = img.shape
            qt_img = QImage(img.data, w, h, w, QImage.Format_Grayscale8)
        pixmap = QPixmap.fromImage(qt_img)
        label_widget.setPixmap(pixmap.scaled(label_widget.width(), label_widget.height(), Qt.KeepAspectRatio))

    def closeEvent(self, event):
        if self.cap.isOpened(): self.cap.release()
        if self.ser: self.ser.close()
        event.accept()

if __name__ == '__main__':
    app = QApplication(sys.argv)
    ex = CMPInspectionApp_AI()
    ex.show()
    sys.exit(app.exec_())