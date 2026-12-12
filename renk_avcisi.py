#!/usr/bin/env python3
"""
GÖREV: "RENK AVCISI — SIRA YOK & PID İLE MERKEZLE"
(ArduCopter SITL + Gazebo Harmonic + GStreamer + OpenCV + Gövde Ekseni PID Kontrol)
===================================================================================

Temiz Mimari Katmanları (6 Bölüm):
  BÖLÜM 1 - AYARLAR, PID KAZANÇLARI VE CANLI SINAV HIZLI DEĞİŞİM PANELİ
  BÖLÜM 2 - PID SINIFI, VERİ MODELLERİ VE ARKA PLAN THREAD SINIFLARI (Kamera, UcusLogger, VideoKaydedici)
  BÖLÜM 3 - MAVLINK HABERLEŞME VE UÇUŞ KOMUTLARI (baglan, mavlink_oku, govde_hiz_gonder...)
  BÖLÜM 4 - GÖRÜNTÜ İŞLEME VE ŞEKİL GEOMETRİSİ (renk_maskesi, sekil_bul, hedef_ara_coklu...)
  BÖLÜM 5 - ROTA, PID İLE GÖRSEL İNİŞ VE BAĞIMSIZ EVE DÖNÜŞ (rota_olustur, hedefe_in, eve_don)
  BÖLÜM 6 - ANA GÖREV AKIŞI (noktaya_git_ve_ara, gorev_calistir, calistir, main)

Kritik Kurallar ve Güvenlik İlkeleri:
  1. Yatay hizalama P yerine X ve Y eksenlerinde iki ayrı PID kontrolcü ile yapılır.
  2. PID girdisi piksel hatasıdır (hata_x = hedef_x - cx, hata_y = hedef_y - cy);
     çıkışı gövde hızıdır (m/s) ve MAV_FRAME_BODY_NED ile gönderilir.
  3. Dikey eksende PID kullanılmaz: hata MERKEZ_TOLERANS_PX içinde art arda
     MERKEZ_SABIT_KARE (5) kare kaldığında sabit hız kademesiyle alçalınır, aksi halde irtifa tutulur.
  4. Yeni hedefe kilitlenildiğinde ve hedef kaybolduğunda her iki PID de sifirla() ile temizlenir.
  5. Havada zorla motor kapatan disarm veya otopilot reboot komutu KESİNLİKLE YOKTUR.
  6. eve_don() görev süresinden (%100) bağımsızdır ve RTL komutunu parametre okumalarından ÖNCE gönderir.
"""

import os
import sys
import csv
import math
import time
import queue
import shutil
import argparse
import threading
import subprocess
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# VPN (CloudflareWARP vb.) veya çevrimdışı ağlarda Gazebo başlıklarının kopmaması ve
# GStreamer h264parse eklentisinin her ortamda bulunması için ortam değişkenleri:
os.environ.setdefault("GZ_IP", "127.0.0.1")
YEREL_GST_YOLU = os.path.expanduser("~/.local/gst_plugins")
if os.path.isdir(YEREL_GST_YOLU):
    mevcut_gst = os.environ.get("GST_PLUGIN_PATH", "")
    if YEREL_GST_YOLU not in mevcut_gst:
        os.environ["GST_PLUGIN_PATH"] = f"{YEREL_GST_YOLU}:{mevcut_gst}" if mevcut_gst else YEREL_GST_YOLU

import cv2
import numpy as np
from pymavlink import mavutil


# =============================================================================
# BÖLÜM 1: AYARLAR, PID KAZANÇLARI VE CANLI SINAV HIZLI DEĞİŞİM PANELİ
# =============================================================================

# --- [HIZLI DEĞİŞİM 1] PID KAZANÇLARI: [Kp, Ki, Kd] ---
# Başlangıç referans değerleri: PID_X = [0.0045, 0.0, 0.0004], PID_Y = [0.0045, 0.000001, 0.0004]
# Bölüm 3'teki 6 setlik deneysel PID ayarlama testleri sonucunda seçilen optimum kazançlar:
PID_X: List[float] = [0.0090, 0.00002, 0.0032]   # Yatay X (Sağ/Sol) ekseni [Kp, Ki, Kd]
PID_Y: List[float] = [0.0090, 0.00002, 0.0032]   # Yatay Y (İleri/Geri) ekseni [Kp, Ki, Kd]

PID_INTEGRAL_SINIRI = 300.0             # İntegral birikim sınırı (piksel * saniye) - windup önleyici
PID_CIKIS_SINIRI = 2.00                 # Maksimum gövde hizalama hızı sınırı (m/s)
PID_DT_MIN_SN = 0.001                   # PID minimum zaman farkı alt sınırı (sn)
PID_DT_MAKS_SN = 0.25                   # PID maksimum zaman farkı üst sınırı (sn)

# Kamera ekseninden drone gövde eksenine (MAV_FRAME_BODY_NED) işaret dönüşümü:
# Görüntüde sağ (+hata_x) -> drone sağa (+vy) gitmeli: işaret +1.0
# Görüntüde yukarı (-hata_y) -> drone ileri (+vx) gitmeli: işaret -1.0
KAMERA_X_GOVDE_ISARETI = 1.0
KAMERA_Y_GOVDE_ISARETI = -1.0

# Merkezleme ve alçalma karar eşikleri:
MERKEZ_TOLERANS_PX = 28.0               # Hedefin merkezde sayılması için piksel hata yarıçapı (px)
MERKEZ_TOLERANSI_PX = MERKEZ_TOLERANS_PX  # Geriye dönük isim uyumluluğu
MERKEZ_SABIT_KARE = 5                   # "Merkezde" saymak için tolerans içinde kalınacak ardışık kare sayısı

# --- [HIZLI DEĞİŞİM 2] ARANACAK HEDEFLER (Sıra YOK: hangisi önce görünürse ona inilir) ---
# Renkler: "kirmizi" | "mavi" | "yesil" | "sari"
# Şekiller: "ucgen" | "kare" | "altigen"
# Örnek: Üçgen yerine kareye indirmek için ("kirmizi", "ucgen") -> ("kirmizi", "kare") yapın.
ARANACAK_HEDEFLER: List[Tuple[str, str]] = [
    ("kirmizi", "ucgen"),
    ("mavi", "altigen"),
]

# --- [HIZLI DEĞİŞİM 3] İRTİFA, HIZ VE SÜRE AYARLARI ---
# Örnek: İrtifayı değiştirmek için sadece TARAMA_IRTIFASI_M değerini güncelleyin.
TARAMA_IRTIFASI_M = 10.0                # Tarama ve touch-and-go sonrası hedef irtifa (m)
TARAMA_HIZI_MS = 4.5                    # Tarama yatay hızı (m/s)
RTL_IRTIFASI_M = 15.0                   # Eve dönüş (RTL_ALT_M) irtifası (m) - 30 m'ye çıkmaz!
RTL_BEKLEME_MS = 2000.0                 # RTL_LOIT_TIME (ms)
YERDE_BEKLEME_SN = 2.5                  # Hedefe indikten sonra yerde bekleme süresi (sn)
GOREV_MAKS_SURE_SN = 300.0              # Toplam görev süresi sınırı (sn)

# --- BAĞIMSIZ ZAMAN AŞIMI (TIMEOUT) SABİTLERİ ---
BAGLANTI_TIMEOUT_SN = 15.0
MOD_TIMEOUT_SN = 15.0
PARAM_TIMEOUT_SN = 5.0
KOMUT_ACK_TIMEOUT_SN = 5.0
ARM_TIMEOUT_SN = 20.0
YUKSELME_TIMEOUT_SN = 40.0
NOKTAYA_GIT_TIMEOUT_SN = 45.0
INIS_TIMEOUT_SN = 80.0
RTL_TIMEOUT_SN = 120.0                  # Görev süresinden (%100) BAĞIMSIZ eve dönüş süresi

# --- HABERLEŞME VE DÖNGÜ PERİYOTLARI ---
MAVLINK_ADRESI = "udpin:0.0.0.0:10001"
DONGU_BEKLEME_SN = 0.02                 # 50 Hz ana kontrol döngüsü
MAVLINK_OKUMA_LIMITI = 60
KOMUT_PERIYODU_SN = 0.10                # 10 Hz MAVLink hız/konum komutu yenileme periyodu
LOGGER_PERIYODU_SN = 0.50               # 2 Hz CSV telemetri kayıt periyodu
VERI_AKISI_HZ = 10
EXTENDED_SYS_STATE_US = 200000          # 5 Hz iniş durumu (landed_state) mesaj periyodu

IRTIFA_TOLERANSI_M = 0.5
WP_KABUL_YARICAPI_M = 2.5
MAKS_EGIM_ACISI_RAD = math.radians(15.0)
BASLANGIC_GUVENLI_IRTIFA_M = 0.5

# --- KAMERA OPTİK VE GIMBAL AYARLARI (gimbal_small_3d/model.sdf) ---
KAMERA_GENISLIK_PX = 640
KAMERA_YUKSEKLIK_PX = 480
KAMERA_FPS = 10.0
KAMERA_YATAY_FOV_RAD = 2.0              # SDF <horizontal_fov>2.0</horizontal_fov> (radyan)
KAMERA_FX = KAMERA_GENISLIK_PX / (2.0 * math.tan(KAMERA_YATAY_FOV_RAD / 2.0))
KAMERA_FY = KAMERA_FX
KAMERA_CX = KAMERA_GENISLIK_PX / 2.0
KAMERA_CY = KAMERA_YUKSEKLIK_PX / 2.0

GIMBAL_PITCH_DERECE = -90.0             # Tam aşağı (-90°) bakış açısı
GIMBAL_YERLESME_SN = 1.8
GIMBAL_PARAMETRELERI: Dict[str, float] = {
    "MNT1_PITCH_MIN": -135.0,
    "MNT1_PITCH_MAX": 45.0,
    "MNT1_ROLL_MIN": -30.0,
    "MNT1_ROLL_MAX": 30.0,
    "MNT1_YAW_MIN": -160.0,
    "MNT1_YAW_MAX": 160.0,
}

GZ_DUNYA_SERVISI = "/world/iris_runway/control"
GZ_KAMERA_TOPIC = (
    "/world/iris_runway/model/iris_with_gimbal/model/gimbal/"
    "link/pitch_link/sensor/camera/image/enable_streaming"
)
GSTREAMER_PORT = 5600
GSTREAMER_PIPELINE = (
    f"udpsrc port={GSTREAMER_PORT} "
    "caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264 "
    "! rtph264depay ! h264parse ! avdec_h264 ! videoconvert "
    "! appsink drop=1 max-buffers=1"
)
KAMERA_TIMEOUT_SN = 15.0

# --- TARAMA ALANI VE FOV TABANLI OTOMATİK ŞERİT ARALIĞI ---
TARAMA_KOSELERI_GPS: List[Tuple[float, float]] = [
    (-35.3634241, 149.1650391),         # Güney-Batı (-18m K, -18m D)
    (-35.3631001, 149.1650391),         # Kuzey-Batı (+18m K, -18m D)
    (-35.3631001, 149.1654357),         # Kuzey-Doğu (+18m K, +18m D)
    (-35.3634241, 149.1654357),         # Güney-Doğu (-18m K, +18m D)
]

# Şerit aralığı hesabı: W_yer = 2 * h * tan(FOV / 2). 10m'de 31.15m; %60 örtüşme ile 12.46m.
KAMERA_YER_GENISLIGI_M = 2.0 * TARAMA_IRTIFASI_M * math.tan(KAMERA_YATAY_FOV_RAD / 2.0)
TARAMA_ORTUSME_ORANI = 0.60
SERIT_ARALIGI_M = KAMERA_YER_GENISLIGI_M * (1.0 - TARAMA_ORTUSME_ORANI)
DUNYA_YARICAPI_M = 6378137.0

# --- RENK (HSV) VE ŞEKİL GEOMETRİ EŞİKLERİ ---
RENK_HSV_ARALIKLARI: Dict[str, List[Tuple[np.ndarray, np.ndarray]]] = {
    "kirmizi": [
        (np.array([0, 85, 65], dtype=np.uint8), np.array([12, 255, 255], dtype=np.uint8)),
        (np.array([165, 85, 65], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8)),
    ],
    "mavi": [
        (np.array([90, 85, 65], dtype=np.uint8), np.array([135, 255, 255], dtype=np.uint8)),
    ],
    "yesil": [
        (np.array([38, 70, 60], dtype=np.uint8), np.array([82, 255, 255], dtype=np.uint8)),
    ],
    "sari": [
        (np.array([20, 85, 80], dtype=np.uint8), np.array([35, 255, 255], dtype=np.uint8)),
    ],
}

MORFOLOJI_BOYUTU = 3
KENAR_MARJI_PX = 10
MIN_KONTUR_ALANI_PX = 120.0
MIN_YAKIN_LEKE_ALANI_PX = 350.0
MIN_KONVEKSLIK_ORANI = 0.88
EPSILON_ORANLARI = (0.020, 0.030, 0.040, 0.050)

UCGEN_MAKS_RECT_DOLULUK = 0.64
UCGEN_MIN_DAIRE_DOLULUK = 0.28
UCGEN_MAKS_DAIRE_DOLULUK = 0.53

KARE_MIN_RECT_DOLULUK = 0.85
KARE_MIN_DAIRE_DOLULUK = 0.54
KARE_MAKS_DAIRE_DOLULUK = 0.74

ALTIGEN_MIN_KOSE = 5
ALTIGEN_MAKS_KOSE = 8
ALTIGEN_MIN_RECT_DOLULUK = 0.65
ALTIGEN_MAKS_RECT_DOLULUK = 0.85
ALTIGEN_MIN_DAIRE_DOLULUK = 0.72
ALTIGEN_MIN_DAIRESELLIK = 0.82

# --- DİKEY ALÇALMA HIZ KADEMELERİ (Dikey eksende PID yoktur!) ---
YAKIN_LEKE_IRTIFASI_M = 2.4
ORTA_ALCALMA_IRTIFASI_M = 3.0
YAKIN_ALCALMA_IRTIFASI_M = 1.2
SON_DOKUNUS_IRTIFASI_M = 0.35

ALCALMA_HIZI_YUKSEK_MS = 0.85           # 3.0 m üstünde merkezlenmişken alçalma hızı (m/s)
ALCALMA_HIZI_ORTA_MS = 0.55             # 1.2 m - 3.0 m arasında alçalma hızı (m/s)
ALCALMA_HIZI_YAKIN_MS = 0.38            # 1.2 m altında hassas alçalma hızı (m/s)
SON_DOKUNUS_HIZI_MS = 0.38              # Son 35 cm yere temas hızı (m/s)

HEDEF_KAYIP_TOLERANS_SN = 0.65          # Bu süreden fazla görünmezse kurtarma tırmanışı başlar
KURTARMA_TIRMANMA_HIZI_MS = 0.80        # Hedef kaybolduğunda yukarı yükselme hızı (m/s)
KURTARMA_MAKS_IRTIFA_M = max(14.0, TARAMA_IRTIFASI_M + 4.0)
KURTARMA_TIMEOUT_SN = 12.0

YER_TEMAS_IRTIFA_M = 0.15
YER_TEMAS_HIZ_MS = 0.08
YER_TEMAS_SURESI_SN = 0.8

KAYIT_KLASORU = os.path.dirname(os.path.abspath(__file__))
VARSAYILAN_CSV = os.path.join(KAYIT_KLASORU, "ucus_kayitlari.csv")
VARSAYILAN_HAM_VIDEO = os.path.join(KAYIT_KLASORU, "ham_kamera.mp4")
VARSAYILAN_ISARETLI_VIDEO = os.path.join(KAYIT_KLASORU, "isaretli_kamera.mp4")
VIDEOLAR_KLASORU = os.path.expanduser("~/Videolar")


# =============================================================================
# BÖLÜM 2: PID SINIFI, VERİ MODELLERİ VE ARKA PLAN SINIFLARI (THREAD'LER)
# =============================================================================

class PID:
    """
    Yarışma standardında ayrık zamanlı PID kontrolcü sınıfı.

    Özellikler:
      - Alanlar: kp, ki, kd, integral_siniri, cikis_siniri
      - Metotlar: guncelle(hata, simdi) ve sifirla()
      - İlk örnekte önceki zaman/hata olmadığı için I ve D terimleri hesaplanmaz (0 alınır).
      - dt değeri [0.001, 0.25] sn aralığına sınırlandırılarak sıfıra bölünme ve sıçrama önlenir.
      - Hem integral toplamı (windup koruması) hem de toplam çıkış hızı kendi sınırlarıyla kesilir.
    """

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        integral_siniri: float = PID_INTEGRAL_SINIRI,
        cikis_siniri: float = PID_CIKIS_SINIRI,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.integral_siniri = abs(float(integral_siniri))
        self.cikis_siniri = abs(float(cikis_siniri))

        # İç durum ve analiz/CSV loglama için son terim kayıtları
        self.integral: float = 0.0
        self.onceki_hata: Optional[float] = None
        self.onceki_zaman: Optional[float] = None
        self.son_p: float = 0.0
        self.son_i: float = 0.0
        self.son_d: float = 0.0
        self.son_cikis: float = 0.0

    def sifirla(self) -> bool:
        """Yeni hedefe kilitlenildiğinde veya hedef kaybolduğunda PID belleğini sıfırlar."""
        self.integral = 0.0
        self.onceki_hata = None
        self.onceki_zaman = None
        self.son_p = 0.0
        self.son_i = 0.0
        self.son_d = 0.0
        self.son_cikis = 0.0
        return True

    def guncelle(self, hata: float, simdi: Optional[float] = None) -> float:
        """
        Piksel hatasını (hedef - merkez) alır, P + I + D hesabıyla sınırlandırılmış
        kontrol çıkışını (m/s) döndürür.
        """
        if simdi is None:
            simdi = time.time()

        p_terimi = self.kp * hata

        # Kural: İlk örnekte dt belirsiz olduğu için I ve D hesaplanmaz!
        if self.onceki_zaman is None or self.onceki_hata is None:
            i_terimi = 0.0
            d_terimi = 0.0
        else:
            # dt'yi 0.001 ile 0.25 sn arasına sınırla
            dt = simdi - self.onceki_zaman
            dt = max(PID_DT_MIN_SN, min(PID_DT_MAKS_SN, dt))

            # İntegrali biriktir ve [-integral_siniri, +integral_siniri] aralığında kes (anti-windup)
            self.integral += hata * dt
            self.integral = max(-self.integral_siniri, min(self.integral_siniri, self.integral))
            i_terimi = self.ki * self.integral

            # Türev terimi: hatanın değişim hızı
            d_terimi = self.kd * ((hata - self.onceki_hata) / dt)

        self.onceki_hata = hata
        self.onceki_zaman = simdi

        # Toplam çıkışı [-cikis_siniri, +cikis_siniri] aralığında kes
        ham_cikis = p_terimi + i_terimi + d_terimi
        cikis = max(-self.cikis_siniri, min(self.cikis_siniri, ham_cikis))

        self.son_p = p_terimi
        self.son_i = i_terimi
        self.son_d = d_terimi
        self.son_cikis = cikis
        return cikis


@dataclass
class Telemetri:
    """Ana döngüdeki tek mavlink_oku() fonksiyonu tarafından güncellenen uçuş verileri."""
    mod: str = "UNKNOWN"
    armed: bool = False
    landed_state: int = 0
    kuzey_m: float = 0.0
    dogu_m: float = 0.0
    irtifa_m: float = 0.0
    ned_irtifa_m: float = 0.0
    vx_ms: float = 0.0
    vy_ms: float = 0.0
    vz_ms: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    ev_lat: Optional[float] = None
    ev_lon: Optional[float] = None
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    yaw_rad: float = 0.0
    yerel_hazir: bool = False
    kuresel_hazir: bool = False
    parametreler: Dict[str, float] = field(default_factory=dict)
    komut_ack: Dict[int, int] = field(default_factory=dict)


@dataclass
class Tespit:
    """Kamerada tespit edilen bir şeklin piksel konumu ve kontur bilgisi."""
    renk: str
    sekil: str
    px: float
    py: float
    merkez_uzakligi_px: float
    alan: float
    kontur: np.ndarray


@dataclass
class InisKaydi:
    """Başarılı bir inişin hedef, süre, piksel hatası ve yere temas NED koordinatı."""
    renk: str
    sekil: str
    son_px_hatasi: float
    inis_suresi_sn: float
    inis_kuzey_m: float
    inis_dogu_m: float


@dataclass
class Istatistik:
    """Uçuş sonu özet raporu, PID durumları ve RTL doğrulama ölçümleri."""
    durum: str = "BASLATILIYOR"
    kilitlenme_sayisi: int = 0
    basarili_inis_sayisi: int = 0
    basarisiz_inis_sayisi: int = 0
    son_piksel_hatasi_px: float = -1.0
    hata_x_px: float = 0.0
    hata_y_px: float = 0.0
    govde_ileri_ms: float = 0.0
    govde_sag_ms: float = 0.0
    merkez_kare_sayaci: int = 0
    inilen_hedefler: List[InisKaydi] = field(default_factory=list)
    kalan_hedefler: List[Tuple[str, str]] = field(default_factory=list)
    rtl_baslangic_rel_alt_m: float = 0.0
    rtl_alt_param_m: float = 0.0
    rtl_maks_rel_alt_m: float = 0.0
    rtl_maks_ned_irtifa_m: float = 0.0


class Kamera:
    """GStreamer H.264 UDP 5600 akışını ayrı thread'de okur; MAVLink döngüsünü bloklamaz."""

    def __init__(self, pipeline: str):
        self.pipeline = pipeline
        self._kilit = threading.Lock()
        self._son_kare: Optional[np.ndarray] = None
        self._kare_no: int = 0
        self._calisiyor: bool = False
        self._thread: Optional[threading.Thread] = None

    def baslat(self, timeout: float = KAMERA_TIMEOUT_SN) -> bool:
        acilis_hatasi = {"var": False}

        def _okuma_dongusu() -> None:
            cap = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
            if not cap.isOpened():
                acilis_hatasi["var"] = True
                return
            while self._calisiyor:
                ok, kare = cap.read()
                if not ok or kare is None:
                    time.sleep(0.005)
                    continue
                with self._kilit:
                    self._son_kare = kare
                    self._kare_no += 1
            cap.release()

        self._calisiyor = True
        self._thread = threading.Thread(target=_okuma_dongusu, daemon=True)
        self._thread.start()

        t0 = time.time()
        while time.time() - t0 < timeout:
            kare, kno = self.kare_al()
            if kare is not None and kno > 0:
                print(f"[OK] Kamera aktif ({kare.shape[1]}x{kare.shape[0]} CAP_GSTREAMER).")
                return True
            if acilis_hatasi["var"]:
                break
            time.sleep(0.05)

        print("[HATA] Kamera GStreamer akışını açamadı!")
        self.kapat()
        return False

    def kare_al(self) -> Tuple[Optional[np.ndarray], int]:
        with self._kilit:
            if self._son_kare is None:
                return None, 0
            return self._son_kare.copy(), self._kare_no

    def kapat(self) -> bool:
        self._calisiyor = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        return True


class UcusLogger:
    """
    Arka planda CSV uçuş kaydı tutar.
    KURAL: Kesinlikle recv_match çağırmaz; yalnızca master.messages sözlüğünü okur.
    """

    def __init__(self, master, csv_yolu: str, istatistik: Istatistik):
        self.master = master
        self.csv_yolu = csv_yolu
        self.istatistik = istatistik
        self._baslangic = time.time()
        self._calisiyor = False
        self._thread: Optional[threading.Thread] = None

    def baslat(self) -> bool:
        os.makedirs(os.path.dirname(os.path.abspath(self.csv_yolu)), exist_ok=True)
        with open(self.csv_yolu, mode="w", newline="", encoding="utf-8") as f:
            csv.writer(f).writerow([
                "zaman_sn", "mod", "armed", "durum", "lat", "lon",
                "relative_alt_m", "ned_irtifa_m", "kuzey_m", "dogu_m",
                "hata_x_px", "hata_y_px", "son_piksel_hatasi_px",
                "govde_ileri_ms", "govde_sag_ms", "merkez_kare", "kalan_hedefler",
            ])
        self._calisiyor = True
        self._thread = threading.Thread(target=self._yaz_dongusu, daemon=True)
        self._thread.start()
        return True

    def _yaz_dongusu(self) -> None:
        while self._calisiyor:
            hb = self.master.messages.get("HEARTBEAT")
            gpos = self.master.messages.get("GLOBAL_POSITION_INT")
            lpos = self.master.messages.get("LOCAL_POSITION_NED")

            mod = mavutil.mode_string_v10(hb) if hb is not None else "UNKNOWN"
            armed = int(bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)) if hb else 0
            lat = (gpos.lat / 1e7) if gpos is not None else 0.0
            lon = (gpos.lon / 1e7) if gpos is not None else 0.0
            rel_alt = (gpos.relative_alt / 1000.0) if gpos is not None else 0.0
            ned_alt = (-lpos.z) if lpos is not None else 0.0
            kuzey = lpos.x if lpos is not None else 0.0
            dogu = lpos.y if lpos is not None else 0.0
            kalan_str = ";".join(f"{r}_{s}" for r, s in self.istatistik.kalan_hedefler)

            with open(self.csv_yolu, mode="a", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow([
                    f"{time.time() - self._baslangic:.2f}",
                    mod,
                    armed,
                    self.istatistik.durum,
                    f"{lat:.7f}",
                    f"{lon:.7f}",
                    f"{rel_alt:.2f}",
                    f"{ned_alt:.2f}",
                    f"{kuzey:.3f}",
                    f"{dogu:.3f}",
                    f"{self.istatistik.hata_x_px:.1f}",
                    f"{self.istatistik.hata_y_px:.1f}",
                    f"{self.istatistik.son_piksel_hatasi_px:.1f}",
                    f"{self.istatistik.govde_ileri_ms:.3f}",
                    f"{self.istatistik.govde_sag_ms:.3f}",
                    self.istatistik.merkez_kare_sayaci,
                    kalan_str,
                ])
            time.sleep(LOGGER_PERIYODU_SN)

    def durum_guncelle(self, yeni_durum: str) -> bool:
        self.istatistik.durum = yeni_durum
        return True

    def kapat(self) -> bool:
        self._calisiyor = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        return True


class VideoKaydedici:
    """Ham ve işaretli kamera görüntülerini kuyruk üzerinden MP4 dosyasına kaydeder."""

    def __init__(self, ham_yol: str, isaretli_yol: str):
        fourcc = cv2.VideoWriter_fourcc(*"mp4v")
        boyut = (KAMERA_GENISLIK_PX, KAMERA_YUKSEKLIK_PX)
        self._ham = cv2.VideoWriter(ham_yol, fourcc, KAMERA_FPS, boyut)
        self._isaretli = cv2.VideoWriter(isaretli_yol, fourcc, KAMERA_FPS, boyut)
        self._kuyruk: "queue.Queue[Tuple[np.ndarray, np.ndarray]]" = queue.Queue(maxsize=50)
        self._calisiyor = True
        self._thread = threading.Thread(target=self._yaz_dongusu, daemon=True)
        self._thread.start()

    def _yaz_dongusu(self) -> None:
        while self._calisiyor or not self._kuyruk.empty():
            try:
                ham, isaretli = self._kuyruk.get(timeout=0.1)
                if self._ham.isOpened():
                    self._ham.write(ham)
                if self._isaretli.isOpened():
                    self._isaretli.write(isaretli)
            except queue.Empty:
                continue

    def ekle(self, ham: np.ndarray, isaretli: np.ndarray) -> bool:
        if not self._kuyruk.full():
            self._kuyruk.put_nowait((ham, isaretli))
        return True

    def kapat(self) -> bool:
        self._calisiyor = False
        if self._thread.is_alive():
            self._thread.join(timeout=3.0)
        self._ham.release()
        self._isaretli.release()
        return True


# =============================================================================
# BÖLÜM 3: MAVLINK HABERLEŞME VE TEMEL UÇUŞ KOMUTLARI
# (Bu katmandaki hiçbir fonksiyon görev süresine bağımlı değildir; kendi timeout'unu alır)
# =============================================================================

def gazebo_devam_et() -> bool:
    """Gazebo simülasyonu duraklatılmışsa (pause) devam ettirir."""
    try:
        subprocess.run(
            [
                "gz", "service", "-s", GZ_DUNYA_SERVISI,
                "--reqtype", "gz.msgs.WorldControl",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "2000", "--req", "pause: false",
            ],
            capture_output=True, text=True, timeout=3.0,
        )
        return True
    except Exception:
        return False


def gazebo_kamera_ac(aktif: bool) -> bool:
    """Gazebo'daki GstCameraPlugin UDP 5600 video yayınını açar veya kapatır."""
    deger = "true" if aktif else "false"
    try:
        sonuc = subprocess.run(
            ["gz", "topic", "-t", GZ_KAMERA_TOPIC, "-m", "gz.msgs.Boolean", "-p", f"data: {deger}"],
            capture_output=True, text=True, timeout=5.0,
        )
        return sonuc.returncode == 0
    except Exception:
        return False


def baglan(adres: str, timeout: float = BAGLANTI_TIMEOUT_SN):
    """MAVLink bağlantısını kurar, HEARTBEAT doğrular ve telemetri yayınlarını başlatır."""
    print(f"[BAĞLANTI] MAVLink bağlanılıyor: {adres} ...")
    master = mavutil.mavlink_connection(adres)
    if master.wait_heartbeat(timeout=timeout) is None:
        print("[HATA] HEARTBEAT alınamadı!")
        return None

    master.mav.request_data_stream_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL, VERI_AKISI_HZ, 1,
    )
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        mavutil.mavlink.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
        EXTENDED_SYS_STATE_US, 0, 0, 0, 0, 0,
    )
    # Home konumunu SADECE OKU (Home asla havada ayarlanmaz!)
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_GET_HOME_POSITION, 0, 0, 0, 0, 0, 0, 0, 0,
    )
    print(f"[OK] Heartbeat alındı (Sistem={master.target_system}).")
    return master


def mavlink_oku(master, telemetri: Telemetri, statustext_yazdir: bool = False) -> bool:
    """
    KURAL: master.recv_match() SADECE ana thread'de bu fonksiyon içinde çağrılır.
    Gelen MAVLink mesajlarıyla Telemetri nesnesini günceller.
    """
    for _ in range(MAVLINK_OKUMA_LIMITI):
        msg = master.recv_match(blocking=False)
        if msg is None:
            break

        tip = msg.get_type()
        if tip == "HEARTBEAT" and msg.get_srcSystem() == master.target_system:
            telemetri.mod = mavutil.mode_string_v10(msg)
            telemetri.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        elif tip == "EXTENDED_SYS_STATE" and msg.get_srcSystem() == master.target_system:
            telemetri.landed_state = int(msg.landed_state)
        elif tip == "LOCAL_POSITION_NED":
            telemetri.kuzey_m = msg.x
            telemetri.dogu_m = msg.y
            telemetri.ned_irtifa_m = -msg.z
            telemetri.vx_ms = msg.vx
            telemetri.vy_ms = msg.vy
            telemetri.vz_ms = msg.vz
            telemetri.yerel_hazir = True
        elif tip == "GLOBAL_POSITION_INT":
            telemetri.lat = msg.lat / 1e7
            telemetri.lon = msg.lon / 1e7
            telemetri.irtifa_m = msg.relative_alt / 1000.0
            telemetri.kuresel_hazir = True
            if telemetri.ev_lat is None and telemetri.lat != 0.0:
                telemetri.ev_lat = telemetri.lat
                telemetri.ev_lon = telemetri.lon
        elif tip == "HOME_POSITION":
            telemetri.ev_lat = msg.latitude / 1e7
            telemetri.ev_lon = msg.longitude / 1e7
        elif tip == "ATTITUDE":
            telemetri.roll_rad = msg.roll
            telemetri.pitch_rad = msg.pitch
            telemetri.yaw_rad = msg.yaw
        elif tip == "PARAM_VALUE":
            ham_ad = msg.param_id
            p_ad = ham_ad.rstrip("\x00") if isinstance(ham_ad, str) else ham_ad.decode("utf-8").rstrip("\x00")
            telemetri.parametreler[p_ad] = float(msg.param_value)
        elif tip == "COMMAND_ACK":
            telemetri.komut_ack[int(msg.command)] = int(msg.result)
        elif tip == "STATUSTEXT" and statustext_yazdir:
            print(f"    [OTOPİLOT] {msg.text}")
    return True


def param_ayarla(
    master,
    telemetri: Telemetri,
    param_adi: str,
    hedef_deger: float,
    timeout: float = PARAM_TIMEOUT_SN,
    tolerans: float = 0.05,
) -> bool:
    """PARAM_SET gönderir ve otopilottan dönen PARAM_VALUE cevabıyla değişimi doğrular."""
    if timeout <= 0.0:
        return False

    telemetri.parametreler.pop(param_adi, None)
    t0 = time.time()
    son_gonderim = 0.0

    while time.time() - t0 < timeout:
        if time.time() - son_gonderim >= 0.8:
            master.mav.param_set_send(
                master.target_system,
                master.target_component,
                param_adi.encode("utf-8"),
                float(hedef_deger),
                mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
            )
            son_gonderim = time.time()

        mavlink_oku(master, telemetri)
        if param_adi in telemetri.parametreler:
            if abs(telemetri.parametreler[param_adi] - hedef_deger) <= tolerans:
                return True
        time.sleep(DONGU_BEKLEME_SN)

    print(f"[UYARI] Parametre onaylanamadı: {param_adi}={hedef_deger}")
    return False


def param_oku(
    master, telemetri: Telemetri, param_adi: str, timeout: float = PARAM_TIMEOUT_SN
) -> Optional[float]:
    """PARAM_REQUEST_READ ile parametrenin otopilottaki güncel değerini okur."""
    if timeout <= 0.0:
        return None

    telemetri.parametreler.pop(param_adi, None)
    t0 = time.time()
    son_istek = 0.0

    while time.time() - t0 < timeout:
        if time.time() - son_istek >= 0.8:
            master.mav.param_request_read_send(
                master.target_system,
                master.target_component,
                param_adi.encode("utf-8"),
                -1,
            )
            son_istek = time.time()

        mavlink_oku(master, telemetri)
        if param_adi in telemetri.parametreler:
            return telemetri.parametreler[param_adi]
        time.sleep(DONGU_BEKLEME_SN)
    return None


def moda_gec(
    master, telemetri: Telemetri, hedef_mod: str, timeout: float = MOD_TIMEOUT_SN
) -> bool:
    """Uçuş modunu değiştirir ve HEARTBEAT ile doğrular (kendi bağımsız timeout'unu kullanır)."""
    if timeout <= 0.0:
        return False

    harita = master.mode_mapping()
    if hedef_mod not in harita:
        print(f"[HATA] '{hedef_mod}' modu otopilot haritasında bulunamadı!")
        return False

    mod_id = harita[hedef_mod]
    t0 = time.time()
    son_gonderim = 0.0

    while time.time() - t0 < timeout:
        if time.time() - son_gonderim >= 0.8:
            master.mav.set_mode_send(
                master.target_system,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mod_id,
            )
            son_gonderim = time.time()

        mavlink_oku(master, telemetri)
        if telemetri.mod == hedef_mod:
            print(f"[OK] Uçuş modu '{hedef_mod}' olarak doğrulandı.")
            return True
        time.sleep(DONGU_BEKLEME_SN)

    print(f"[HATA] '{hedef_mod}' moduna geçiş {timeout:.1f} sn içinde başarısız oldu!")
    return False


def arm_et(master, telemetri: Telemetri, timeout: float = ARM_TIMEOUT_SN) -> bool:
    """Standart güvenlik kontrolleriyle ARM eder (zorla motor açma/kapama veya reboot yoktur)."""
    if timeout <= 0.0:
        return False

    print(f"[ARM] Motorlar ARM ediliyor (Timeout: {timeout:.0f} sn)...")
    t0 = time.time()
    son_komut = 0.0

    while time.time() - t0 < timeout:
        if time.time() - son_komut >= 1.8:
            master.mav.command_long_send(
                master.target_system, master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0,
            )
            son_komut = time.time()

        mavlink_oku(master, telemetri, statustext_yazdir=True)
        if telemetri.armed:
            print("[OK] Drone ARM edildi!")
            return True
        time.sleep(DONGU_BEKLEME_SN)

    print("[HATA] ARM işlemi zaman aşımına uğradı!")
    return False


def kamerayi_asagi_cevir(
    master, telemetri: Telemetri, timeout: float = KOMUT_ACK_TIMEOUT_SN
) -> bool:
    """Gimbal açı sınırlarını doğrular ve kamerayı -90° aşağı çevirip COMMAND_ACK bekler."""
    if timeout <= 0.0:
        return False

    print(f"[KAMERA] Gimbal {GIMBAL_PITCH_DERECE:.0f}° aşağı çevriliyor...")
    for p_adi, p_deger in GIMBAL_PARAMETRELERI.items():
        if not param_ayarla(master, telemetri, p_adi, p_deger, timeout=PARAM_TIMEOUT_SN):
            return False

    komut_id = mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL
    telemetri.komut_ack.pop(komut_id, None)

    t0 = time.time()
    son_gonderim = 0.0
    onaylandi = False

    while time.time() - t0 < timeout:
        if time.time() - son_gonderim >= 0.8:
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                komut_id,
                0,
                GIMBAL_PITCH_DERECE,
                0.0,
                0.0,
                0.0, 0.0, 0.0,
                mavutil.mavlink.MAV_MOUNT_MODE_MAVLINK_TARGETING,
            )
            son_gonderim = time.time()

        mavlink_oku(master, telemetri)
        if telemetri.komut_ack.get(komut_id) == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            onaylandi = True
            break
        time.sleep(DONGU_BEKLEME_SN)

    if not onaylandi:
        print("[HATA] Gimbal DO_MOUNT_CONTROL komutu onaylanmadı!")
        return False

    yerlesme_bitis = time.time() + GIMBAL_YERLESME_SN
    while time.time() < yerlesme_bitis:
        mavlink_oku(master, telemetri)
        time.sleep(DONGU_BEKLEME_SN)

    print("[OK] Gimbal -90° aşağı çevrildi ve onaylandı.")
    return True


def konum_gonder(
    master, kuzey_m: float, dogu_m: float, irtifa_m: float, yaw_rad: float = 0.0
) -> bool:
    """Tarama noktalarına gitmek için MAV_FRAME_LOCAL_NED konum hedefi gönderir."""
    # Maske 0b0000101111111000: Sadece X, Y, Z konumu ve Yaw açısı aktif.
    master.mav.set_position_target_local_ned_send(
        0, master.target_system, master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        0b0000101111111000,
        kuzey_m, dogu_m, -abs(irtifa_m),
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0, yaw_rad, 0.0,
    )
    return True


def govde_hiz_gonder(
    master, ileri_ms: float, sag_ms: float, asagi_ms: float
) -> bool:
    """
    BÖLÜM 2 KURALI: PID çıkışlarını drone gövde ekseninde (MAV_FRAME_BODY_NED) hız olarak gönderir.
      - ileri_ms (+vx): Pozitifse drone burnunun baktığı yöne (ileri) gider.
      - sag_ms   (+vy): Pozitifse drone kendi sağına gider.
      - asagi_ms (+vz): Pozitifse alçalır, 0.0 ise irtifayı tutar, negatifse yükselir.
    Maske 0b0000110111000111 (3527): Konum, ivme, yaw ve yaw_rate kapalı; yalnızca VX, VY, VZ hızları aktif.
    """
    master.mav.set_position_target_local_ned_send(
        0,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_NED,
        0b0000110111000111,
        0.0, 0.0, 0.0,
        float(ileri_ms), float(sag_ms), float(asagi_ms),
        0.0, 0.0, 0.0, 0.0, 0.0,
    )
    return True


def guided_yuksel(
    master,
    telemetri: Telemetri,
    hedef_irtifa: float,
    timeout: float = YUKSELME_TIMEOUT_SN,
    kamera: Optional[Kamera] = None,
    kaydedici: Optional[VideoKaydedici] = None,
    son_kare_no: Optional[List[int]] = None,
    kalan: Optional[List[Tuple[str, str]]] = None,
) -> bool:
    """GUIDED modda hedef irtifaya yükselir; kamera açıksa tırmanışta da tespiti kapatmaz."""
    if timeout <= 0.0:
        return False

    print(f"[YÜKSELİŞ] GUIDED modda {hedef_irtifa:.1f} m irtifaya çıkılıyor...")
    t0 = time.time()
    son_komut = 0.0
    son_yazdirma = 0.0
    yerden_kalkis = (
        telemetri.irtifa_m < 0.8
        or telemetri.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
    )

    while time.time() - t0 < timeout:
        mavlink_oku(master, telemetri, statustext_yazdir=True)
        if telemetri.mod != "GUIDED":
            print(f"[HATA] Yükseliş sırasında mod '{telemetri.mod}' oldu!")
            return False

        if yerden_kalkis:
            if son_komut == 0.0 or (telemetri.irtifa_m < 0.4 and time.time() - son_komut >= 2.0):
                master.mav.command_long_send(
                    master.target_system, master.target_component,
                    mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                    0, 0, 0, 0, 0, 0, 0, hedef_irtifa,
                )
                son_komut = time.time()
        elif time.time() - son_komut >= 0.25:
            konum_gonder(master, telemetri.kuzey_m, telemetri.dogu_m, hedef_irtifa)
            son_komut = time.time()

        if kamera is not None and son_kare_no is not None:
            ham, kno = kamera.kare_al()
            if ham is not None and kno > son_kare_no[0]:
                son_kare_no[0] = kno
                isaretli = ham.copy()
                if kalan is not None:
                    hedef_ara_coklu(ham, kalan, cizim_karesi=isaretli)
                hud_ciz(isaretli, telemetri, f"YUKSELIS -> {hedef_irtifa:.1f}m")
                if kaydedici is not None:
                    kaydedici.ekle(ham, isaretli)

        if time.time() - son_yazdirma >= 1.2:
            print(f"    İrtifa: {telemetri.irtifa_m:.2f} m / {hedef_irtifa:.1f} m")
            son_yazdirma = time.time()

        if telemetri.irtifa_m >= (hedef_irtifa - IRTIFA_TOLERANSI_M) and telemetri.yerel_hazir:
            print(f"[OK] Hedef irtifaya ulaşıldı ({telemetri.irtifa_m:.2f} m).")
            return True

        time.sleep(DONGU_BEKLEME_SN)

    print(f"[HATA] {timeout:.1f} sn içinde {hedef_irtifa:.1f} m irtifaya ulaşılamadı!")
    return False


# =============================================================================
# BÖLÜM 4: GÖRÜNTÜ İŞLEME VE ŞEKİL GEOMETRİSİ
# =============================================================================

def hud_ciz(kare: np.ndarray, telemetri: Telemetri, alt_metin: str = "") -> bool:
    """Video karesi üzerine merkez artısı, MERKEZ_TOLERANS_PX çemberi ve uçuş bilgisini çizer."""
    cx, cy = int(KAMERA_CX), int(KAMERA_CY)
    cv2.line(kare, (cx - 18, cy), (cx + 18, cy), (255, 255, 255), 1)
    cv2.line(kare, (cx, cy - 18), (cx, cy + 18), (255, 255, 255), 1)
    cv2.circle(kare, (cx, cy), int(MERKEZ_TOLERANS_PX), (255, 255, 0), 1)
    cv2.putText(
        kare,
        f"Mod:{telemetri.mod} Irt:{telemetri.irtifa_m:.2f}m K:{telemetri.kuzey_m:.1f} D:{telemetri.dogu_m:.1f}",
        (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 2,
    )
    if alt_metin:
        cv2.putText(
            kare, alt_metin, (10, KAMERA_YUKSEKLIK_PX - 14),
            cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 2,
        )
    return True


def renk_maskesi(hsv: np.ndarray, renk: str) -> np.ndarray:
    """İstenen rengin HSV maskesini üretir ve morfolojik açma (MORPH_OPEN) ile gürültüyü siler."""
    araliklar = RENK_HSV_ARALIKLARI.get(renk, [])
    if not araliklar:
        return np.zeros(hsv.shape[:2], dtype=np.uint8)

    maske = cv2.inRange(hsv, araliklar[0][0], araliklar[0][1])
    for alt, ust in araliklar[1:]:
        maske = cv2.bitwise_or(maske, cv2.inRange(hsv, alt, ust))

    cekirdek = np.ones((MORFOLOJI_BOYUTU, MORFOLOJI_BOYUTU), np.uint8)
    return cv2.morphologyEx(maske, cv2.MORPH_OPEN, cekirdek)


def sekil_bul(kontur: np.ndarray) -> Optional[Tuple[str, float, float, np.ndarray]]:
    """
    Konturu 3 ayrı geometrik ölçütle ('ucgen' | 'kare' | 'altigen', px, py, hull) olarak sınıflandırır:
      1) Çoklu epsilon approxPolyDP köşe sayısı (3 vs 4 vs 5..8)
      2) minAreaRect dikdörtgen doluluğu (Üçgen ~0.50, Altıgen ~0.75, Kare ~1.00)
      3) minEnclosingCircle daire doluluğu (Üçgen ~0.41, Kare ~0.64, Altıgen ~0.83)
    """
    alan = cv2.contourArea(kontur)
    if alan < MIN_KONTUR_ALANI_PX:
        return None

    hull = cv2.convexHull(kontur)
    hull_alani = cv2.contourArea(hull)
    if hull_alani <= 1e-6 or (alan / hull_alani) < MIN_KONVEKSLIK_ORANI:
        return None

    cevre = cv2.arcLength(hull, True)
    if cevre <= 1e-6:
        return None

    rect = cv2.minAreaRect(hull)
    rect_alani = rect[1][0] * rect[1][1]
    if rect_alani <= 1e-6:
        return None
    rect_doluluk = hull_alani / rect_alani

    (_, _), yaricap = cv2.minEnclosingCircle(hull)
    daire_alani = math.pi * yaricap * yaricap
    if daire_alani <= 1e-6:
        return None
    daire_doluluk = hull_alani / daire_alani
    dairesellik = (4.0 * math.pi * hull_alani) / (cevre * cevre)

    koseler = [len(cv2.approxPolyDP(hull, eps * cevre, True)) for eps in EPSILON_ORANLARI]

    moment = cv2.moments(kontur)
    if moment["m00"] <= 1e-6:
        return None
    px = moment["m10"] / moment["m00"]
    py = moment["m01"] / moment["m00"]

    if (
        koseler.count(3) >= 2
        and rect_doluluk <= UCGEN_MAKS_RECT_DOLULUK
        and UCGEN_MIN_DAIRE_DOLULUK <= daire_doluluk <= UCGEN_MAKS_DAIRE_DOLULUK
    ):
        return "ucgen", px, py, hull

    if (
        sum(1 for k in koseler if ALTIGEN_MIN_KOSE <= k <= ALTIGEN_MAKS_KOSE) >= 2
        and ALTIGEN_MIN_RECT_DOLULUK <= rect_doluluk <= ALTIGEN_MAKS_RECT_DOLULUK
        and daire_doluluk >= ALTIGEN_MIN_DAIRE_DOLULUK
        and dairesellik >= ALTIGEN_MIN_DAIRESELLIK
    ):
        return "altigen", px, py, hull

    if (
        koseler.count(4) >= 2
        and rect_doluluk >= KARE_MIN_RECT_DOLULUK
        and KARE_MIN_DAIRE_DOLULUK <= daire_doluluk <= KARE_MAKS_DAIRE_DOLULUK
    ):
        return "kare", px, py, hull

    return None


def hedef_ara_coklu(
    kare: np.ndarray,
    kalan: List[Tuple[str, str]],
    cizim_karesi: Optional[np.ndarray] = None,
    kenar_kontrolu: bool = True,
) -> Optional[Tespit]:
    """
    Yalnızca 'kalan' listesindeki (renk, şekil) çiftlerini hedef kabul eder.
    Aynı karede birden fazla geçerli hedef varsa ekran merkezine (cx, cy) en yakın olanı seçer.
    """
    yukseklik, genislik = kare.shape[:2]
    hsv = cv2.cvtColor(kare, cv2.COLOR_BGR2HSV)
    bulunanlar: List[Tespit] = []

    taranacak_renkler = list(dict.fromkeys(["kirmizi", "mavi"] + [r for r, _ in kalan]))

    for renk in taranacak_renkler:
        maske = renk_maskesi(hsv, renk)
        konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for kontur in konturlar:
            if kenar_kontrolu:
                bx, by, bw, bh = cv2.boundingRect(kontur)
                if (
                    bx <= KENAR_MARJI_PX
                    or by <= KENAR_MARJI_PX
                    or (bx + bw) >= (genislik - KENAR_MARJI_PX)
                    or (by + bh) >= (yukseklik - KENAR_MARJI_PX)
                ):
                    continue

            sonuc = sekil_bul(kontur)
            if sonuc is None:
                continue

            sekil, px, py, hull = sonuc
            merkez_uzaklik = math.hypot(px - KAMERA_CX, py - KAMERA_CY)
            hedef_mi = (renk, sekil) in kalan

            if hedef_mi:
                bulunanlar.append(
                    Tespit(
                        renk=renk,
                        sekil=sekil,
                        px=px,
                        py=py,
                        merkez_uzakligi_px=merkez_uzaklik,
                        alan=cv2.contourArea(kontur),
                        kontur=hull,
                    )
                )

            if cizim_karesi is not None:
                ciz_renk = (0, 255, 0) if hedef_mi else (0, 165, 255)
                etiket = f"HEDEF: {renk} {sekil} ({merkez_uzaklik:.0f}px)" if hedef_mi else f"ELENDI: {renk} {sekil}"
                cv2.drawContours(cizim_karesi, [hull], -1, ciz_renk, 2)
                cv2.circle(cizim_karesi, (int(px), int(py)), 5, ciz_renk, -1)
                cv2.putText(
                    cizim_karesi, etiket,
                    (max(5, int(px) - 65), max(35, int(py) - 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.46, ciz_renk, 2,
                )

    if not bulunanlar:
        return None

    secilen = min(bulunanlar, key=lambda h: h.merkez_uzakligi_px)
    if len(bulunanlar) >= 2:
        if cizim_karesi is not None:
            cv2.circle(cizim_karesi, (int(secilen.px), int(secilen.py)), 12, (0, 255, 255), 2)
        ozet = ", ".join(f"{h.renk}_{h.sekil}({h.merkez_uzakligi_px:.1f}px)" for h in bulunanlar)
        print(f"  [ÇOKLU HEDEF] Aynı karede: [{ozet}] -> Merkeze yakın seçildi: {secilen.renk}_{secilen.sekil}")

    return secilen


def yakin_leke_bul(
    kare: np.ndarray,
    hedef_renk: str,
    hedef_sekil: str,
    cizim_karesi: Optional[np.ndarray] = None,
) -> Optional[Tuple[float, float]]:
    """
    Alçak irtifada (< 2.4 m) hedef şekil büyüyüp kadraj kenarlarına taştığında,
    yanıltıcı şekilleri eleyerek ekran merkezine en yakın hedef renk lekesinin merkezini bulur.
    """
    yukseklik, genislik = kare.shape[:2]
    hsv = cv2.cvtColor(kare, cv2.COLOR_BGR2HSV)
    maske = renk_maskesi(hsv, hedef_renk)
    konturlar, _ = cv2.findContours(maske, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    en_iyi: Optional[Tuple[float, float, np.ndarray]] = None
    en_kucuk_uzaklik = float("inf")

    for kontur in konturlar:
        if cv2.contourArea(kontur) < MIN_YAKIN_LEKE_ALANI_PX:
            continue

        # Kontur kadrajın tamamen içindeyse ve başka bir şekil (örn. yanıltıcı kare) ise ele!
        bx, by, bw, bh = cv2.boundingRect(kontur)
        iceride = (bx > 6 and by > 6 and (bx + bw) < (genislik - 6) and (by + bh) < (yukseklik - 6))
        if iceride:
            sinif = sekil_bul(kontur)
            if sinif is not None and sinif[0] != hedef_sekil:
                continue

        moment = cv2.moments(kontur)
        if moment["m00"] <= 1e-6:
            continue
        px = moment["m10"] / moment["m00"]
        py = moment["m01"] / moment["m00"]

        merkez_uzaklik = math.hypot(px - KAMERA_CX, py - KAMERA_CY)
        # Yakın irtifada hedef zaten merkeze yakındır; köşedeki uzak yanıltıcı lekeleri kabul etme
        if merkez_uzaklik < en_kucuk_uzaklik and merkez_uzaklik <= 180.0:
            en_kucuk_uzaklik = merkez_uzaklik
            en_iyi = (px, py, kontur)

    if en_iyi is None:
        return None

    px, py, secilen_kontur = en_iyi
    if cizim_karesi is not None:
        cv2.drawContours(cizim_karesi, [secilen_kontur], -1, (0, 255, 0), 2)
        cv2.circle(cizim_karesi, (int(px), int(py)), 7, (0, 255, 0), -1)
    return px, py


# =============================================================================
# BÖLÜM 5: ROTA OLUŞTURMA, PID İLE GÖRSEL İNİŞ VE BAĞIMSIZ EVE DÖNÜŞ (RTL)
# =============================================================================

def rota_olustur(telemetri: Telemetri) -> List[Tuple[float, float]]:
    """GPS tarama köşelerini yerel NED metresine çevirip FOV şerit aralığıyla zikzak rota üretir."""
    if telemetri.kuresel_hazir and telemetri.yerel_hazir and telemetri.lat != 0.0:
        ref_lat = telemetri.lat - math.degrees(telemetri.kuzey_m / DUNYA_YARICAPI_M)
        ref_lon = telemetri.lon - math.degrees(
            telemetri.dogu_m / (DUNYA_YARICAPI_M * math.cos(math.radians(telemetri.lat)))
        )
    else:
        ref_lat = telemetri.ev_lat or telemetri.lat
        ref_lon = telemetri.ev_lon or telemetri.lon

    kuzeyler = [math.radians(lat - ref_lat) * DUNYA_YARICAPI_M for lat, _ in TARAMA_KOSELERI_GPS]
    dogular = [
        math.radians(lon - ref_lon) * DUNYA_YARICAPI_M * math.cos(math.radians(ref_lat))
        for _, lon in TARAMA_KOSELERI_GPS
    ]

    min_k, maks_k = min(kuzeyler), max(kuzeyler)
    min_d, maks_d = min(dogular), max(dogular)
    serit_sayisi = max(2, int(math.ceil((maks_d - min_d) / SERIT_ARALIGI_M)))
    adim_d = (maks_d - min_d) / serit_sayisi

    rota: List[Tuple[float, float]] = []
    ileri = True
    for i in range(serit_sayisi + 1):
        dogu_y = min_d + i * adim_d
        rota.append((min_k if ileri else maks_k, dogu_y))
        rota.append((maks_k if ileri else min_k, dogu_y))
        ileri = not ileri

    print(
        f"[ROTA] İrtifa: {TARAMA_IRTIFASI_M:.1f}m | Görüş genişliği: {KAMERA_YER_GENISLIGI_M:.1f}m | "
        f"Şerit aralığı: {SERIT_ARALIGI_M:.2f}m ({len(rota)} nokta)"
    )
    return rota


def hedefe_in(
    master,
    telemetri: Telemetri,
    kamera: Kamera,
    kaydedici: Optional[VideoKaydedici],
    logger: UcusLogger,
    istatistik: Istatistik,
    son_kare_no: List[int],
    pid_x: PID,
    pid_y: PID,
    hedef: Tuple[str, str],
    ilk_px: float,
    ilk_py: float,
    timeout: float,
) -> bool:
    """
    BÖLÜM 2 — PID İLE MERKEZLE VE İN:
      - Girdi: Piksel hatası (hata_x = hedef_x - cx, hata_y = hedef_y - cy).
      - Çıkış: Gövde hızı (m/s), MAV_FRAME_BODY_NED ile gönderilir:
          ileri = KAMERA_Y_GOVDE_ISARETI * pid_y.guncelle(hata_y, simdi)
          sag   = KAMERA_X_GOVDE_ISARETI * pid_x.guncelle(hata_x, simdi)
      - Yeni hedefe kilitlenince ve hedef kaybolunca pid_x.sifirla() ve pid_y.sifirla() çağrılır.
      - Dikey PID yoktur: hata MERKEZ_TOLERANS_PX içinde art arda MERKEZ_SABIT_KARE (5) kare
        kaldığında ("merkezde") sabit hızla alçalır, aksi halde irtifayı tutar (vz = 0).
      - Hedef görünmüyorken kesinlikle alçalmaz; kayıp sürerse yükselerek tekrar arar.
    """
    if timeout <= 0.0:
        return False

    hedef_renk, hedef_sekil = hedef
    etiket = f"{hedef_renk}_{hedef_sekil}".upper()
    logger.durum_guncelle(f"INIS_{etiket}")

    # KURAL: Yeni hedefe kilitlenince her iki PID'yi de sıfırla!
    pid_x.sifirla()
    pid_y.sifirla()

    t0 = time.time()
    hata_x = ilk_px - KAMERA_CX
    hata_y = ilk_py - KAMERA_CY
    son_px_hatasi = math.hypot(hata_x, hata_y)

    # İlk kilitlenme karesiyle PID'nin ilk (sadece P) frenleme hızını hemen hesapla
    ileri_hiz = KAMERA_Y_GOVDE_ISARETI * pid_y.guncelle(hata_y, t0)
    sag_hiz = KAMERA_X_GOVDE_ISARETI * pid_x.guncelle(hata_x, t0)
    merkez_sayaci = 1 if son_px_hatasi <= MERKEZ_TOLERANS_PX else 0
    govde_hiz_gonder(master, ileri_hiz, sag_hiz, 0.0)

    istatistik.hata_x_px = hata_x
    istatistik.hata_y_px = hata_y
    istatistik.son_piksel_hatasi_px = son_px_hatasi
    istatistik.govde_ileri_ms = ileri_hiz
    istatistik.govde_sag_ms = sag_hiz
    istatistik.merkez_kare_sayaci = merkez_sayaci

    print(
        f"[KİLİTLENDİ - PID] {etiket} | İlk hata: (dx={hata_x:+.1f}px, dy={hata_y:+.1f}px, "
        f"toplam={son_px_hatasi:.1f}px)"
    )

    son_komut = t0
    son_yazdirma = 0.0
    son_gorulme = t0
    karede_gorunuyor = True
    pid_kayipta_sifirlandi = False
    kurtarma_t0: Optional[float] = None
    son_dokunus = False
    yer_temas_t0: Optional[float] = None

    while time.time() - t0 < timeout:
        mavlink_oku(master, telemetri)
        if telemetri.mod != "GUIDED":
            print(f"[HATA] İniş sırasında mod '{telemetri.mod}' oldu!")
            return False

        # 1. Yeni kamera karesi geldiğinde hedefi bul ve PID'leri güncelle (10 Hz gerçek ölçüm)
        ham, kno = kamera.kare_al()
        if ham is not None and kno > son_kare_no[0]:
            son_kare_no[0] = kno
            simdi = time.time()
            isaretli = ham.copy()
            merkez_px_py: Optional[Tuple[float, float]] = None

            if telemetri.irtifa_m >= YAKIN_LEKE_IRTIFASI_M:
                # kenar_kontrolu=True: Kadraj köşesinden yarım kesilen bir karenin üçgen sanılmasını önler
                tespit = hedef_ara_coklu(ham, [hedef], cizim_karesi=isaretli, kenar_kontrolu=True)
                if tespit is not None:
                    merkez_px_py = (tespit.px, tespit.py)

            if merkez_px_py is None and telemetri.irtifa_m < 3.5:
                merkez_px_py = yakin_leke_bul(ham, hedef_renk, hedef_sekil, cizim_karesi=isaretli)

            if merkez_px_py is not None:
                karede_gorunuyor = True
                pid_kayipta_sifirlandi = False
                son_gorulme = simdi
                kurtarma_t0 = None

                hata_x = merkez_px_py[0] - KAMERA_CX
                hata_y = merkez_px_py[1] - KAMERA_CY
                anlik_hata_px = math.hypot(hata_x, hata_y)

                if telemetri.irtifa_m >= SON_DOKUNUS_IRTIFASI_M:
                    son_px_hatasi = anlik_hata_px

                # KURAL: "Merkezde" demek için hata MERKEZ_TOLERANS_PX içinde
                # art arda MERKEZ_SABIT_KARE (5) kare kalmalıdır!
                if anlik_hata_px <= MERKEZ_TOLERANS_PX:
                    merkez_sayaci += 1
                else:
                    merkez_sayaci = 0

                # KURAL: Gövde ekseni PID hız hesabı
                ileri_hiz = KAMERA_Y_GOVDE_ISARETI * pid_y.guncelle(hata_y, simdi)
                sag_hiz = KAMERA_X_GOVDE_ISARETI * pid_x.guncelle(hata_x, simdi)

                istatistik.hata_x_px = hata_x
                istatistik.hata_y_px = hata_y
                istatistik.son_piksel_hatasi_px = son_px_hatasi
                istatistik.govde_ileri_ms = ileri_hiz
                istatistik.govde_sag_ms = sag_hiz
                istatistik.merkez_kare_sayaci = merkez_sayaci
            else:
                # Bu karede hedef görünmedi: ardışık merkez sayacını sıfırla, alçalmayı durdur!
                karede_gorunuyor = False
                merkez_sayaci = 0
                ileri_hiz = 0.0
                sag_hiz = 0.0
                istatistik.merkez_kare_sayaci = 0
                istatistik.govde_ileri_ms = 0.0
                istatistik.govde_sag_ms = 0.0

            merkez_etiketi = "MERKEZDE" if merkez_sayaci >= MERKEZ_SABIT_KARE else f"HIZALA({merkez_sayaci}/{MERKEZ_SABIT_KARE})"
            hud_ciz(
                isaretli, telemetri,
                f"PID {etiket} | ex:{hata_x:+.0f} ey:{hata_y:+.0f}px | {merkez_etiketi}",
            )
            if kaydedici is not None:
                kaydedici.ekle(ham, isaretli)

        # 2. Yere temas ve başarı doğrulaması
        if son_dokunus or telemetri.irtifa_m <= YER_TEMAS_IRTIFA_M:
            hareketsiz = (telemetri.irtifa_m <= YER_TEMAS_IRTIFA_M and abs(telemetri.vz_ms) <= YER_TEMAS_HIZ_MS)
            yer_temas_t0 = (yer_temas_t0 or time.time()) if hareketsiz else None

            gercekten_indi = (
                telemetri.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
                or (yer_temas_t0 is not None and (time.time() - yer_temas_t0) >= YER_TEMAS_SURESI_SN)
            )
            if gercekten_indi:
                govde_hiz_gonder(master, 0.0, 0.0, 0.0)
                inis_suresi = time.time() - t0
                kabul_siniri_px = 2.0 * MERKEZ_TOLERANS_PX
                basarili = son_dokunus and (son_px_hatasi < kabul_siniri_px)
                sonuc_str = "BAŞARILI" if basarili else "BAŞARISIZ"
                print(
                    f"[İNİŞ SONUCU] {etiket} | Süre: {inis_suresi:.2f} sn | "
                    f"İniş NED: (K:{telemetri.kuzey_m:.2f}m, D:{telemetri.dogu_m:.2f}m) | "
                    f"Son piksel hatası: {son_px_hatasi:.1f} px (< {kabul_siniri_px:.1f} px) -> {sonuc_str}"
                )
                if basarili:
                    istatistik.inilen_hedefler.append(
                        InisKaydi(
                            renk=hedef_renk,
                            sekil=hedef_sekil,
                            son_px_hatasi=son_px_hatasi,
                            inis_suresi_sn=inis_suresi,
                            inis_kuzey_m=telemetri.kuzey_m,
                            inis_dogu_m=telemetri.dogu_m,
                        )
                    )
                return basarili

        # 3. 10 Hz gövde hız komutunu (MAV_FRAME_BODY_NED) gönder
        if time.time() - son_komut < KOMUT_PERIYODU_SN:
            time.sleep(DONGU_BEKLEME_SN)
            continue
        son_komut = time.time()

        if son_dokunus:
            govde_hiz_gonder(master, 0.0, 0.0, SON_DOKUNUS_HIZI_MS)
            continue

        hedef_kayip = (time.time() - son_gorulme) > HEDEF_KAYIP_TOLERANS_SN
        if hedef_kayip:
            # KURAL: Hedef kaybolunca her iki PID'yi de sifirla() ve kör alçalma yapma!
            if not pid_kayipta_sifirlandi:
                pid_x.sifirla()
                pid_y.sifirla()
                pid_kayipta_sifirlandi = True
                merkez_sayaci = 0

            kurtarma_t0 = kurtarma_t0 or time.time()
            if time.time() - kurtarma_t0 > KURTARMA_TIMEOUT_SN:
                print(f"[HATA] {etiket} hedefi kayboldu ve kurtarma süresinde bulunamadı!")
                govde_hiz_gonder(master, 0.0, 0.0, 0.0)
                return False

            # Yavaşça yükselerek kamera görüş alanını genişlet ve hedefi tekrar yakala
            asagi_hiz = -KURTARMA_TIRMANMA_HIZI_MS if telemetri.irtifa_m < KURTARMA_MAKS_IRTIFA_M else 0.0
            govde_hiz_gonder(master, 0.0, 0.0, asagi_hiz)
            continue

        merkezde_mi = karede_gorunuyor and (merkez_sayaci >= MERKEZ_SABIT_KARE)

        # Son 35 cm'de merkezlenmiş durumdaysa dikey son dokunuşa geç
        if telemetri.irtifa_m <= SON_DOKUNUS_IRTIFASI_M and merkezde_mi:
            son_dokunus = True
            govde_hiz_gonder(master, 0.0, 0.0, SON_DOKUNUS_HIZI_MS)
            continue

        # KURAL: Dikey PID değil! Merkezdeyse (5 ardışık kare tolerans içinde) alçal, değilse irtifayı tut (0.0)
        if not merkezde_mi:
            asagi_hiz = 0.0
        elif telemetri.irtifa_m > ORTA_ALCALMA_IRTIFASI_M:
            asagi_hiz = ALCALMA_HIZI_YUKSEK_MS
        elif telemetri.irtifa_m > YAKIN_ALCALMA_IRTIFASI_M:
            asagi_hiz = ALCALMA_HIZI_ORTA_MS
        else:
            asagi_hiz = ALCALMA_HIZI_YAKIN_MS

        govde_hiz_gonder(master, ileri_hiz, sag_hiz, asagi_hiz)

        if time.time() - son_yazdirma >= 1.5:
            print(
                f"    [PID {etiket}] İrt:{telemetri.irtifa_m:.2f}m | "
                f"ex:{hata_x:+.1f}px ey:{hata_y:+.1f}px | "
                f"İleri:{ileri_hiz:+.2f} Sağ:{sag_hiz:+.2f} Aşağı:{asagi_hiz:.2f}m/s | "
                f"MerkezKare:{merkez_sayaci}/{MERKEZ_SABIT_KARE}"
            )
            son_yazdirma = time.time()

    govde_hiz_gonder(master, 0.0, 0.0, 0.0)
    print(f"[UYARI] {etiket} inişi ayrılan sürede ({timeout:.1f} sn) tamamlanamadı!")
    return False


def yerde_bekle(
    master,
    telemetri: Telemetri,
    kamera: Kamera,
    kaydedici: Optional[VideoKaydedici],
    son_kare_no: List[int],
    kalan: List[Tuple[str, str]],
    sure: float,
) -> bool:
    """Touch-and-go inişi sonrası yerde beklerken telemetri ve kamera kaydını sürdürür."""
    if sure <= 0.0:
        return True

    bitis = time.time() + sure
    while time.time() < bitis:
        mavlink_oku(master, telemetri)
        ham, kno = kamera.kare_al()
        if ham is not None and kno > son_kare_no[0]:
            son_kare_no[0] = kno
            isaretli = ham.copy()
            hedef_ara_coklu(ham, kalan, cizim_karesi=isaretli)
            hud_ciz(isaretli, telemetri, "YERDE BEKLEME (TOUCH-AND-GO)")
            if kaydedici is not None:
                kaydedici.ekle(ham, isaretli)
        time.sleep(DONGU_BEKLEME_SN)
    return True


def eve_don(
    master,
    telemetri: Telemetri,
    kamera: Optional[Kamera],
    kaydedici: Optional[VideoKaydedici],
    logger: UcusLogger,
    istatistik: Istatistik,
    son_kare_no: List[int],
) -> bool:
    """
    RTL, iniş ve disarm işleminin yapıldığı TEK noktadır (try/finally içinden çağrılır).
    KRİTİK MİMARİ:
      1. Görev süresine (300 sn / 40 sn) HİÇBİR ŞEKİLDE bağlı değildir; kendi bağımsız
         MOD_TIMEOUT_SN ve RTL_TIMEOUT_SN sürelerini kullanır.
      2. RTL mod komutu, tüm parametre okuma/ayarlama işlemlerinden ÖNCE gönderilir.
    """
    mavlink_oku(master, telemetri)
    if not telemetri.armed:
        logger.durum_guncelle("DISARM_TAMAM")
        return True

    logger.durum_guncelle("RTL_EVE_DONUS")
    print("\n--- EVE DÖNÜŞ BAŞLATILIYOR (BAĞIMSIZ RTL + İNİŞ + DISARM) ---")

    # Yalnızca tam yerde temas halindeyken (ON_GROUND) ve Home'dan uzaktaysa önce yerden kesil
    ev_uzaklik = math.hypot(telemetri.kuzey_m, telemetri.dogu_m)
    yerde_uzakta = (
        telemetri.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        and telemetri.irtifa_m < 0.4
        and ev_uzaklik > 2.5
    )
    if yerde_uzakta:
        if not guided_yuksel(
            master, telemetri, TARAMA_IRTIFASI_M, timeout=YUKSELME_TIMEOUT_SN,
            kamera=kamera, kaydedici=kaydedici, son_kare_no=son_kare_no,
            kalan=istatistik.kalan_hedefler,
        ):
            print("[UYARI] RTL öncesi kalkış tamamlanamadı, doğrudan RTL komutu gönderiliyor...")

    istatistik.rtl_baslangic_rel_alt_m = telemetri.irtifa_m
    istatistik.rtl_maks_rel_alt_m = telemetri.irtifa_m
    istatistik.rtl_maks_ned_irtifa_m = telemetri.ned_irtifa_m

    # 1. ÖNCE doğrudan RTL mod komutunu gönder (parametre okumasından ÖNCE!)
    if not moda_gec(master, telemetri, "RTL", timeout=MOD_TIMEOUT_SN):
        return False

    # 2. RTL aktifken doğrulama raporu için RTL_ALT_M değerini kaydet
    rtl_alt_degeri = (
        telemetri.parametreler.get("RTL_ALT_M")
        or param_oku(master, telemetri, "RTL_ALT_M", timeout=PARAM_TIMEOUT_SN)
        or RTL_IRTIFASI_M
    )
    istatistik.rtl_alt_param_m = rtl_alt_degeri
    print(
        f"[RTL ÖLÇÜM] RTL aktif -> Başlangıç relative_alt: {istatistik.rtl_baslangic_rel_alt_m:.2f} m | "
        f"RTL_ALT_M: {rtl_alt_degeri:.2f} m"
    )

    # 3. Kendi bağımsız RTL_TIMEOUT_SN süresiyle eve dönüş ve DISARM bekle
    t0 = time.time()
    son_yazdirma = 0.0
    yerde_t0: Optional[float] = None

    while time.time() - t0 < RTL_TIMEOUT_SN:
        mavlink_oku(master, telemetri, statustext_yazdir=True)
        istatistik.rtl_maks_rel_alt_m = max(istatistik.rtl_maks_rel_alt_m, telemetri.irtifa_m)
        istatistik.rtl_maks_ned_irtifa_m = max(istatistik.rtl_maks_ned_irtifa_m, telemetri.ned_irtifa_m)

        if kamera is not None:
            ham, kno = kamera.kare_al()
            if ham is not None and kno > son_kare_no[0]:
                son_kare_no[0] = kno
                isaretli = ham.copy()
                hud_ciz(isaretli, telemetri, f"RTL EVE DONUS | MaksIrt:{istatistik.rtl_maks_rel_alt_m:.1f}m")
                if kaydedici is not None:
                    kaydedici.ekle(ham, isaretli)

        if time.time() - son_yazdirma >= 1.5:
            print(
                f"    [RTL] relative_alt: {telemetri.irtifa_m:.2f} m | "
                f"NED irtifa: {telemetri.ned_irtifa_m:.2f} m | "
                f"Home mesafe: {math.hypot(telemetri.kuzey_m, telemetri.dogu_m):.1f} m"
            )
            son_yazdirma = time.time()

        if not telemetri.armed:
            logger.durum_guncelle("DISARM_TAMAM")
            print(
                f"[OK] Eve iniş ve DISARM tamamlandı! "
                f"RTL Maksimum İrtifa: {istatistik.rtl_maks_rel_alt_m:.2f} m "
                f"(RTL_ALT_M={rtl_alt_degeri:.1f} m)."
            )
            return True

        # Home'a tam inip yerde sabitlendiyse standart güvenli disarm gönder (param2=0)
        ev_mesafe = math.hypot(telemetri.kuzey_m, telemetri.dogu_m)
        yerde_mi = (
            ev_mesafe <= 2.5
            and telemetri.irtifa_m <= 0.20
            and abs(telemetri.vz_ms) <= 0.08
            and telemetri.landed_state == mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        )
        yerde_t0 = (yerde_t0 or time.time()) if yerde_mi else None
        if yerde_t0 is not None and (time.time() - yerde_t0) >= 2.0:
            master.mav.command_long_send(
                master.target_system, master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 0, 0, 0, 0, 0, 0, 0,
            )
            yerde_t0 = time.time()

        time.sleep(DONGU_BEKLEME_SN)

    print("[HATA] eve_don (RTL + Disarm) zaman aşımına uğradı!")
    return False


# =============================================================================
# BÖLÜM 6: ANA GÖREV AKIŞI (noktaya_git_ve_ara, gorev_calistir, calistir, main)
# =============================================================================

def kalan_gorev_suresi(baslangic: float, maks_sure: float) -> float:
    """Yalnızca arama ve iniş görev aşaması için kalan süreyi hesaplar."""
    return max(0.0, maks_sure - (time.time() - baslangic))


def noktaya_git_ve_ara(
    master,
    telemetri: Telemetri,
    kamera: Kamera,
    kaydedici: Optional[VideoKaydedici],
    logger: UcusLogger,
    istatistik: Istatistik,
    son_kare_no: List[int],
    pid_x: PID,
    pid_y: PID,
    kalan: List[Tuple[str, str]],
    wp_no: int,
    toplam_wp: int,
    hedef_k: float,
    hedef_d: float,
    baslangic: float,
    maks_sure: float,
) -> bool:
    """
    Bir tarama noktasına (waypoint) uçarken her kamera karesinde hedef_ara_coklu çalıştırır.
    Hedef görürse PID ile görsel iniş (hedefe_in) -> yerde bekleme -> tekrar yükselme yapar.
    """
    logger.durum_guncelle(f"TARAMA_WP_{wp_no}")
    print(f"[TARAMA] WP {wp_no}/{toplam_wp} -> (K:{hedef_k:.1f}m, D:{hedef_d:.1f}m) | Kalan: {kalan}")

    wp_t0 = time.time()
    son_komut = 0.0

    while kalan:
        if kalan_gorev_suresi(baslangic, maks_sure) <= 0.0:
            print(f"[SÜRE DOLDU] Görev süresi ({maks_sure:.0f} sn) doldu! Arama durduruluyor, eve dönülecek...")
            govde_hiz_gonder(master, 0.0, 0.0, 0.0)
            return False

        if time.time() - wp_t0 >= NOKTAYA_GIT_TIMEOUT_SN:
            print(f"[UYARI] WP {wp_no} süresi doldu, sıradaki noktaya geçiliyor.")
            return True

        mavlink_oku(master, telemetri)
        if telemetri.mod != "GUIDED":
            print(f"[HATA] Tarama sırasında mod '{telemetri.mod}' oldu!")
            return False

        if time.time() - son_komut >= 0.25:
            konum_gonder(master, hedef_k, hedef_d, TARAMA_IRTIFASI_M)
            son_komut = time.time()

        ham, kno = kamera.kare_al()
        secilen: Optional[Tespit] = None
        if ham is not None and kno > son_kare_no[0]:
            son_kare_no[0] = kno
            isaretli = ham.copy()
            secilen = hedef_ara_coklu(ham, kalan, cizim_karesi=isaretli, kenar_kontrolu=True)
            hud_ciz(isaretli, telemetri, f"TARAMA WP {wp_no}/{toplam_wp} | Kalan:{len(kalan)}")
            if kaydedici is not None:
                kaydedici.ekle(ham, isaretli)

        egim_uygun = (
            abs(telemetri.roll_rad) <= MAKS_EGIM_ACISI_RAD
            and abs(telemetri.pitch_rad) <= MAKS_EGIM_ACISI_RAD
        )
        if secilen is None or not egim_uygun:
            if math.hypot(hedef_k - telemetri.kuzey_m, hedef_d - telemetri.dogu_m) <= WP_KABUL_YARICAPI_M:
                return True
            time.sleep(DONGU_BEKLEME_SN)
            continue

        # Hedef yakalandı -> PID ile merkezleyerek in!
        yakalanan = (secilen.renk, secilen.sekil)
        istatistik.kilitlenme_sayisi += 1

        inis_suresi = min(INIS_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))
        inis_ok = hedefe_in(
            master, telemetri, kamera, kaydedici, logger, istatistik,
            son_kare_no, pid_x, pid_y, yakalanan, secilen.px, secilen.py, timeout=inis_suresi,
        )

        if inis_ok:
            kalan.remove(yakalanan)
            istatistik.kalan_hedefler = list(kalan)
            istatistik.basarili_inis_sayisi += 1
            print(f"[OK] {yakalanan} tamamlandı ve listeden çıkarıldı! Kalan: {kalan}")
            bekleme_sn = min(YERDE_BEKLEME_SN, kalan_gorev_suresi(baslangic, maks_sure))
            yerde_bekle(master, telemetri, kamera, kaydedici, son_kare_no, kalan, sure=bekleme_sn)
        else:
            if kalan_gorev_suresi(baslangic, maks_sure) <= 0.0:
                print(f"[SÜRE DOLDU] Görev süresi ({maks_sure:.0f} sn) doldu! Eve dönülecek...")
                return False
            istatistik.basarisiz_inis_sayisi += 1
            print(f"[UYARI] {yakalanan} inişi başarısız sayıldı, listede tutuluyor.")

        if kalan_gorev_suresi(baslangic, maks_sure) <= 0.0:
            print(f"[SÜRE DOLDU] Görev süresi ({maks_sure:.0f} sn) doldu! Eve dönülecek...")
            return False

        # Touch-and-go: Tekrar tarama irtifasına yüksel
        logger.durum_guncelle("DOKUN_VE_KALK")
        yuksel_sn = min(YUKSELME_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))
        if not guided_yuksel(
            master, telemetri, TARAMA_IRTIFASI_M, timeout=yuksel_sn,
            kamera=kamera, kaydedici=kaydedici, son_kare_no=son_kare_no, kalan=kalan,
        ):
            return False

        wp_t0 = time.time()
        son_komut = 0.0

    return True


def gorev_calistir(
    master,
    telemetri: Telemetri,
    kamera: Kamera,
    kaydedici: Optional[VideoKaydedici],
    logger: UcusLogger,
    istatistik: Istatistik,
    son_kare_no: List[int],
    baslangic: float,
    maks_sure: float,
) -> bool:
    """
    Düz (iç içe if içermeyen) ana görev akışı:
    Parametre Hazırlığı -> GUIDED -> ARM -> Kalkış -> Kamera & Gimbal -> PID ile Tarama & İnişler.
    """
    logger.durum_guncelle("HAZIRLIK")

    if not param_ayarla(master, telemetri, "RTL_ALT_M", RTL_IRTIFASI_M) and not param_ayarla(
        master, telemetri, "RTL_ALT", RTL_IRTIFASI_M * 100.0
    ):
        return False
    if not param_ayarla(master, telemetri, "RTL_LOIT_TIME", RTL_BEKLEME_MS):
        return False

    hiz_ok = param_ayarla(master, telemetri, "WP_SPD", TARAMA_HIZI_MS)
    if not hiz_ok and not param_ayarla(master, telemetri, "WPNAV_SPEED", TARAMA_HIZI_MS * 100.0):
        return False

    if not moda_gec(master, telemetri, "GUIDED", timeout=min(MOD_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))):
        return False
    if not arm_et(master, telemetri, timeout=min(ARM_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))):
        return False

    logger.durum_guncelle("ILK_KALKIS")
    kalkis_sn = min(YUKSELME_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))
    if not guided_yuksel(master, telemetri, TARAMA_IRTIFASI_M, timeout=kalkis_sn):
        return False

    logger.durum_guncelle("KAMERA_HAZIRLIK")
    if not gazebo_kamera_ac(aktif=True):
        print("[HATA] Gazebo kamera yayını başlatılamadı!")
        return False
    if not kamerayi_asagi_cevir(master, telemetri, timeout=min(KOMUT_ACK_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))):
        return False
    if not kamera.baslat(timeout=min(KAMERA_TIMEOUT_SN, kalan_gorev_suresi(baslangic, maks_sure))):
        return False

    # X ve Y eksenleri için iki ayrı PID kontrolcü oluştur
    pid_x = PID(PID_X[0], PID_X[1], PID_X[2], PID_INTEGRAL_SINIRI, PID_CIKIS_SINIRI)
    pid_y = PID(PID_Y[0], PID_Y[1], PID_Y[2], PID_INTEGRAL_SINIRI, PID_CIKIS_SINIRI)
    print(f"[PID AKTİF] PID_X={PID_X} | PID_Y={PID_Y} | Tolerans={MERKEZ_TOLERANS_PX}px ({MERKEZ_SABIT_KARE} kare)")

    kalan: List[Tuple[str, str]] = list(ARANACAK_HEDEFLER)
    istatistik.kalan_hedefler = list(kalan)
    rota = rota_olustur(telemetri)

    for wp_no, (hedef_k, hedef_d) in enumerate(rota, start=1):
        if not kalan:
            break
        devam = noktaya_git_ve_ara(
            master, telemetri, kamera, kaydedici, logger, istatistik,
            son_kare_no, pid_x, pid_y, kalan, wp_no, len(rota), hedef_k, hedef_d, baslangic, maks_sure,
        )
        if not devam:
            return False

    if kalan:
        logger.durum_guncelle("KISMI_BITIS")
        print(f"[KISMİ BİTİŞ] Rota tamamlandı, bulunamayan hedefler: {kalan}. Eve dönülüyor...")
        return False

    logger.durum_guncelle("TAM_BASARI")
    print("[TAM BAŞARI] Tüm hedefler PID ile merkezlendi ve üzerine inildi! Eve dönülüyor...")
    return True


def ozet_yazdir(istatistik: Istatistik, tam_basari: bool, baslangic: float, csv_yolu: str) -> bool:
    """Uçuş sonunda toplam süre, iniş süreleri, NED koordinatları ve RTL ölçümünü yazdırır."""
    toplam_sure = time.time() - baslangic
    if tam_basari:
        sonuc = "TAM BAŞARI (Tüm hedefler tamamlandı)"
    elif istatistik.basarili_inis_sayisi > 0:
        sonuc = "KISMİ TAMAMLANDI (Bulunan hedeflere inildi)"
    else:
        sonuc = "BAŞARISIZ / SÜRE DOLDU (Güvenli RTL yapıldı)"

    print("\n" + "=" * 76)
    print("                    UÇUŞ SONU GÖREV ÖZETİ (PID KONTROL)")
    print("=" * 76)
    print(f"  * Görev Sonucu             : {sonuc}")
    print(f"  * PID Kazançları           : PID_X={PID_X} | PID_Y={PID_Y}")
    print(f"  * Toplam Uçuş Süresi       : {toplam_sure:.1f} sn")
    print(f"  * Kilitlenme Sayısı        : {istatistik.kilitlenme_sayisi}")
    print(f"  * Başarılı İniş Sayısı     : {istatistik.basarili_inis_sayisi}")
    print(f"  * Başarısız İniş Sayısı    : {istatistik.basarisiz_inis_sayisi}")
    for sira, kayit in enumerate(istatistik.inilen_hedefler, start=1):
        print(
            f"  * {sira}. İnilen Hedef          : {kayit.renk}_{kayit.sekil} | "
            f"İniş Süresi: {kayit.inis_suresi_sn:.2f} sn | "
            f"Konum NED: (K:{kayit.inis_kuzey_m:.3f}m, D:{kayit.inis_dogu_m:.3f}m) | "
            f"Son Px Hata: {kayit.son_px_hatasi:.1f} px"
        )
    print(f"  * Kalan Hedefler           : {istatistik.kalan_hedefler}")
    print(
        f"  * RTL Doğrulaması          : RTL_ALT_M={istatistik.rtl_alt_param_m:.1f}m | "
        f"Başlangıç rel_alt={istatistik.rtl_baslangic_rel_alt_m:.2f}m | "
        f"Maks rel_alt={istatistik.rtl_maks_rel_alt_m:.2f}m"
    )
    print(f"  * Uçuş Kayıt CSV           : {csv_yolu}")
    print("=" * 76)
    return True


def calistir(
    csv_yolu: str,
    ham_video_yolu: str,
    isaretli_video_yolu: str,
    maks_sure: float = GOREV_MAKS_SURE_SN,
) -> bool:
    """Sistem ve güvenlik kontrollerini yapar, görevi çalıştırır ve try/finally ile RTL sağlar."""
    if "GStreamer:                   YES" not in cv2.getBuildInformation():
        print("[HATA] OpenCV GStreamer desteği ('GStreamer: YES') bulunamadı!")
        return False

    baslangic = time.time()
    telemetri = Telemetri()
    istatistik = Istatistik(kalan_hedefler=list(ARANACAK_HEDEFLER))
    son_kare_no = [0]

    gazebo_devam_et()
    gazebo_kamera_ac(aktif=False)

    master = baglan(MAVLINK_ADRESI, timeout=BAGLANTI_TIMEOUT_SN)
    if master is None:
        return False

    t_okuma = time.time() + 0.6
    while time.time() < t_okuma:
        mavlink_oku(master, telemetri)
        time.sleep(DONGU_BEKLEME_SN)

    # GÜVENLİK KONTROLÜ: Başlangıçta drone ARM veya havadaysa motorlara KESİNLİKLE dokunulmaz!
    if telemetri.armed or telemetri.irtifa_m > BASLANGIC_GUVENLI_IRTIFA_M:
        print(
            f"[GÜVENLİK HATASI] Drone zaten ARM durumunda (armed={telemetri.armed}) veya havada "
            f"(irtifa={telemetri.irtifa_m:.2f} m)! Havada motor kapatmak düşüşe yol açacağı için "
            "motorlara müdahale edilmeden çıkılıyor. Lütfen önce dronu güvenli şekilde indirin."
        )
        return False

    kamera = Kamera(GSTREAMER_PIPELINE)
    kaydedici = VideoKaydedici(ham_video_yolu, isaretli_video_yolu)
    logger = UcusLogger(master, csv_yolu, istatistik)
    if not logger.baslat():
        return False

    gorev_tam_basari = False
    eve_donus_basari = False

    try:
        gorev_tam_basari = gorev_calistir(
            master, telemetri, kamera, kaydedici, logger, istatistik, son_kare_no, baslangic, maks_sure
        )
    finally:
        eve_donus_basari = eve_don(
            master, telemetri, kamera, kaydedici, logger, istatistik, son_kare_no
        )
        kamera.kapat()
        gazebo_kamera_ac(aktif=False)
        kaydedici.kapat()
        logger.kapat()

        if os.path.isdir(VIDEOLAR_KLASORU):
            for v_yol in (ham_video_yolu, isaretli_video_yolu):
                if os.path.isfile(v_yol):
                    shutil.copy2(v_yol, os.path.join(VIDEOLAR_KLASORU, os.path.basename(v_yol)))

        ozet_yazdir(istatistik, gorev_tam_basari, baslangic, csv_yolu)

    return eve_donus_basari and (gorev_tam_basari or istatistik.basarili_inis_sayisi > 0)


def main() -> int:
    parser = argparse.ArgumentParser(description="GÖREV: RENK AVCISI - PID İLE MERKEZLE")
    parser.add_argument("--csv", default=VARSAYILAN_CSV, help="Uçuş kayıt CSV yolu")
    parser.add_argument("--ham-video", default=VARSAYILAN_HAM_VIDEO, help="Ham video kayıt yolu")
    parser.add_argument("--isaretli-video", default=VARSAYILAN_ISARETLI_VIDEO, help="İşaretli video kayıt yolu")
    parser.add_argument("--sure", type=float, default=GOREV_MAKS_SURE_SN, help="Maksimum görev süresi (sn)")
    args = parser.parse_args()

    basarili = calistir(args.csv, args.ham_video, args.isaretli_video, maks_sure=args.sure)
    return 0 if basarili else 1


if __name__ == "__main__":
    cikis_kodu = main()
    if "debugpy" not in sys.modules:
        sys.exit(cikis_kodu)
