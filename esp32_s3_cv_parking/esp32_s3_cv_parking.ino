#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_camera.h>
#include <smart-parking-cv_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"

constexpr int PIN_DAYA_KAMERA = -1;
constexpr int PIN_RESET_KAMERA = -1;
constexpr int PIN_DETAK_UTAMA_KAMERA = 15;
constexpr int PIN_DATA_SERIAL_KAMERA = 4;
constexpr int PIN_DETAK_SERIAL_KAMERA = 5;
constexpr int PIN_DATA_SEMBILAN_KAMERA = 16;
constexpr int PIN_DATA_DELAPAN_KAMERA = 17;
constexpr int PIN_DATA_TUJUH_KAMERA = 18;
constexpr int PIN_DATA_ENAM_KAMERA = 12;
constexpr int PIN_DATA_LIMA_KAMERA = 10;
constexpr int PIN_DATA_EMPAT_KAMERA = 8;
constexpr int PIN_DATA_TIGA_KAMERA = 9;
constexpr int PIN_DATA_DUA_KAMERA = 11;
constexpr int PIN_SINKRONISASI_VERTIKAL_KAMERA = 6;
constexpr int PIN_REFERENSI_HORIZONTAL_KAMERA = 7;
constexpr int PIN_DETAK_PIKSEL_KAMERA = 13;

constexpr char NAMA_JARINGAN_NIRKABEL[] = "dhea1";
constexpr char KATA_SANDI_JARINGAN_NIRKABEL[] = "19061998";
constexpr char NAMA_TITIK_AKSES_PRATINJAU[] = "SmartParking-Kamera";
constexpr char KATA_SANDI_TITIK_AKSES_PRATINJAU[] = "12345678";
constexpr char ALAMAT_SERVER_PARKIR[] = "https://smart-parking-pied-phi.vercel.app/api/parking/update";
constexpr char KUNCI_OTENTIKASI_SERVER[] = "esp32_f4ddc76ddf44300dca55f3f403869f2e068b0a64322a8344";

constexpr int JUMLAH_SLOT_PARKIR = 4;
constexpr int LEBAR_BINGKAI_KAMERA = 320;
constexpr int TINGGI_BINGKAI_KAMERA = 240;
constexpr int JUMLAH_KANAL_WARNA = 3;
constexpr size_t KAPASITAS_GAMBAR_TERKOMPRESI = 65536;
constexpr int JUMLAH_MAKSIMUM_DETEKSI = 12;

constexpr float AMBANG_KEYAKINAN_MOBIL = 0.50f;
constexpr float AMBANG_KEYAKINAN_BERTAHAN_MOBIL = 0.45f;
constexpr uint8_t JUMLAH_BINGKAI_KONFIRMASI_MOBIL = 2;
constexpr uint8_t JUMLAH_BINGKAI_KONFIRMASI_KOSONG = 3;
constexpr unsigned long JEDA_PERUBAHAN_STATUS_MILIDETIK = 2000UL;
constexpr unsigned long INTERVAL_DETAK_JANTUNG_MILIDETIK = 15000UL;
constexpr unsigned long BATAS_WAKTU_KONEKSI_JARINGAN_MILIDETIK = 10000UL;
constexpr float JARAK_SIMULASI_TERISI_SENTIMETER = 15.0f;
constexpr float JARAK_SIMULASI_KOSONG_SENTIMETER = 100.0f;

struct PaketDataParkir {
    bool adaBarang;
    float jarakCm;
};

struct ZonaDeteksiSlot {
    int koordinatKiri;
    int koordinatAtas;
    int lebarZona;
    int tinggiZona;
};

struct HasilDeteksiObjek {
    char namaKelas[16];
    float tingkatKeyakinan;
    int posisiHorizontal;
    int posisiVertikal;
};

const uint8_t ALAMAT_PENERIMA_SLOT[JUMLAH_SLOT_PARKIR][6] = {
    {0xF0, 0x08, 0xD1, 0x3D, 0x8C, 0x70},
    {0x10, 0xB4, 0x1D, 0x13, 0xF2, 0x7C},
    {0xF0, 0x08, 0xD1, 0x3D, 0xA3, 0xFC},
    {0x80, 0x53, 0xE0, 0x05, 0xEE, 0x44}
};

const ZonaDeteksiSlot DAFTAR_ZONA_SLOT[JUMLAH_SLOT_PARKIR] = {
    {0, 0, 80, 240},
    {80, 0, 80, 240},
    {160, 0, 80, 240},
    {240, 0, 80, 240}
};

const char HALAMAN_PRATINJAU_KAMERA[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pratinjau Kamera Smart Parking</title>
<style>
body{margin:0;padding:16px;font-family:system-ui,sans-serif;background:#0f172a;color:#f8fafc;display:flex;flex-direction:column;align-items:center;gap:12px}
.wadah{position:relative;width:320px;height:240px;border:2px solid #334155;border-radius:8px;overflow:hidden;background:#020617}
img,canvas{position:absolute;top:0;left:0;width:320px;height:240px}
.panel{background:#1e293b;padding:10px 14px;border-radius:8px;font-size:14px;width:320px;box-sizing:border-box}
button{width:320px;padding:12px;border:none;border-radius:8px;background:#2563eb;color:#ffffff;font-weight:700;font-size:15px;cursor:pointer}
button:active{background:#1d4ed8}
</style>
</head>
<body>
<h3 style="margin:0">Smart Parking ESP32-S3</h3>
<div class="wadah">
<img id="gambarKamera" src="/gambar" alt="Kamera">
<canvas id="lapisanOverlay" width="320" height="240"></canvas>
</div>
<button id="tombolSimpanFoto" type="button">Simpan Foto untuk Dataset</button>
<div class="panel" id="infoKoordinat">Arahkan kursor ke gambar untuk lihat koordinat (X, Y)</div>
<div class="panel" id="infoStatus">Memuat status...</div>
<script>
const elemenGambar=document.getElementById('gambarKamera');
const kanvas=document.getElementById('lapisanOverlay');
const konteks=kanvas.getContext('2d');
const tombolSimpanFoto=document.getElementById('tombolSimpanFoto');
const infoKoordinat=document.getElementById('infoKoordinat');
const infoStatus=document.getElementById('infoStatus');
let jumlahFotoTersimpan=0;
tombolSimpanFoto.addEventListener('click',async()=>{
 try{
  const respon=await fetch('/gambar?unduh='+Date.now());
  const berkas=await respon.blob();
  const tautan=document.createElement('a');
  tautan.href=URL.createObjectURL(berkas);
  jumlahFotoTersimpan++;
  tautan.download='maket_'+Date.now()+'.jpg';
  tautan.click();
  URL.revokeObjectURL(tautan.href);
  tombolSimpanFoto.textContent='Simpan Foto untuk Dataset ('+jumlahFotoTersimpan+' tersimpan)';
 }catch(kesalahan){}
});
kanvas.addEventListener('mousemove',(acara)=>{
 const batas=kanvas.getBoundingClientRect();
 const posisiX=Math.round(acara.clientX-batas.left);
 const posisiY=Math.round(acara.clientY-batas.top);
 infoKoordinat.textContent='Koordinat kursor -> X: '+posisiX+' , Y: '+posisiY;
});
async function perbaruiTampilan(){
 try{
  const respon=await fetch('/status');
  const data=await respon.json();
  konteks.clearRect(0,0,320,240);
  data.zona.forEach((slot,urutan)=>{
   konteks.strokeStyle=slot.terisi?'#ef4444':'#22c55e';
   konteks.lineWidth=2;
   konteks.strokeRect(slot.x,slot.y,slot.lebar,slot.tinggi);
   konteks.fillStyle=slot.terisi?'#ef4444':'#22c55e';
   konteks.font='bold 12px sans-serif';
   konteks.fillText('Slot '+(urutan+1)+(slot.terisi?' TERISI':' KOSONG'),slot.x+4,slot.y+16);
  });
  data.deteksi.forEach((objek)=>{
   const adalahMobil=objek.kelas==='car';
   konteks.fillStyle=adalahMobil?'#38bdf8':'#facc15';
   konteks.beginPath();
   konteks.arc(objek.x,objek.y,6,0,Math.PI*2);
   konteks.fill();
   konteks.font='bold 11px sans-serif';
   konteks.fillText(objek.kelas+' '+Math.round(objek.keyakinan*100)+'%',objek.x+8,objek.y+4);
  });
  infoStatus.textContent=data.zona.map((slot,urutan)=>'Slot '+(urutan+1)+': '+(slot.terisi?'TERISI':'KOSONG')).join(' | ');
 }catch(kesalahan){}
 elemenGambar.src='/gambar?waktu='+Date.now();
}
setInterval(perbaruiTampilan,500);
perbaruiTampilan();
</script>
</body>
</html>
)rawliteral";

WebServer peladenWebLokal(80);
SemaphoreHandle_t kunciAksesPratinjau = nullptr;
uint8_t *penampungGambarWarna = nullptr;
uint8_t *penampungGambarTerkompresi = nullptr;
uint8_t *penampungGambarKirimWeb = nullptr;
size_t panjangGambarTerkompresi = 0;
uint8_t penghitungBingkaiMobil[JUMLAH_SLOT_PARKIR] = {0, 0, 0, 0};
uint8_t penghitungBingkaiKosong[JUMLAH_SLOT_PARKIR] = {0, 0, 0, 0};
bool statusSlotTerisi[JUMLAH_SLOT_PARKIR] = {false, false, false, false};
bool statusSlotTersinkronisasi[JUMLAH_SLOT_PARKIR] = {false, false, false, false};
HasilDeteksiObjek daftarDeteksiTerakhir[JUMLAH_MAKSIMUM_DETEKSI];
int jumlahDeteksiTerakhir = 0;
unsigned long waktuKirimServerTerakhir = 0;
bool sinkronisasiAwalSelesai = false;

bool inisialisasiKamera() {
    camera_config_t konfigurasiKamera = {};
    konfigurasiKamera.ledc_channel = LEDC_CHANNEL_0;
    konfigurasiKamera.ledc_timer = LEDC_TIMER_0;
    konfigurasiKamera.pin_d0 = PIN_DATA_DUA_KAMERA;
    konfigurasiKamera.pin_d1 = PIN_DATA_TIGA_KAMERA;
    konfigurasiKamera.pin_d2 = PIN_DATA_EMPAT_KAMERA;
    konfigurasiKamera.pin_d3 = PIN_DATA_LIMA_KAMERA;
    konfigurasiKamera.pin_d4 = PIN_DATA_ENAM_KAMERA;
    konfigurasiKamera.pin_d5 = PIN_DATA_TUJUH_KAMERA;
    konfigurasiKamera.pin_d6 = PIN_DATA_DELAPAN_KAMERA;
    konfigurasiKamera.pin_d7 = PIN_DATA_SEMBILAN_KAMERA;
    konfigurasiKamera.pin_xclk = PIN_DETAK_UTAMA_KAMERA;
    konfigurasiKamera.pin_pclk = PIN_DETAK_PIKSEL_KAMERA;
    konfigurasiKamera.pin_vsync = PIN_SINKRONISASI_VERTIKAL_KAMERA;
    konfigurasiKamera.pin_href = PIN_REFERENSI_HORIZONTAL_KAMERA;
    konfigurasiKamera.pin_sccb_sda = PIN_DATA_SERIAL_KAMERA;
    konfigurasiKamera.pin_sccb_scl = PIN_DETAK_SERIAL_KAMERA;
    konfigurasiKamera.pin_pwdn = PIN_DAYA_KAMERA;
    konfigurasiKamera.pin_reset = PIN_RESET_KAMERA;
    konfigurasiKamera.xclk_freq_hz = 20000000;
    konfigurasiKamera.pixel_format = PIXFORMAT_JPEG;
    konfigurasiKamera.frame_size = FRAMESIZE_QVGA;
    konfigurasiKamera.jpeg_quality = 12;
    konfigurasiKamera.fb_count = 2;
    konfigurasiKamera.fb_location = CAMERA_FB_IN_PSRAM;
    konfigurasiKamera.grab_mode = CAMERA_GRAB_LATEST;

    esp_err_t kesalahanKamera = esp_camera_init(&konfigurasiKamera);
    if (kesalahanKamera != ESP_OK) {
        return false;
    }

    sensor_t *sensorKamera = esp_camera_sensor_get();
    if (sensorKamera != nullptr) {
        sensorKamera->set_whitebal(sensorKamera, 1);
        sensorKamera->set_awb_gain(sensorKamera, 1);
        sensorKamera->set_wb_mode(sensorKamera, 0);
        sensorKamera->set_exposure_ctrl(sensorKamera, 1);
        sensorKamera->set_gain_ctrl(sensorKamera, 1);
        sensorKamera->set_contrast(sensorKamera, 1);
        if (sensorKamera->id.PID == OV3660_PID) {
            sensorKamera->set_vflip(sensorKamera, 1);
            sensorKamera->set_brightness(sensorKamera, 1);
            sensorKamera->set_saturation(sensorKamera, 0);
        }
    }

    size_t ukuranPenampungWarna = LEBAR_BINGKAI_KAMERA * TINGGI_BINGKAI_KAMERA * JUMLAH_KANAL_WARNA;
    penampungGambarWarna = static_cast<uint8_t *>(ps_malloc(ukuranPenampungWarna));
    penampungGambarTerkompresi = static_cast<uint8_t *>(ps_malloc(KAPASITAS_GAMBAR_TERKOMPRESI));
    penampungGambarKirimWeb = static_cast<uint8_t *>(ps_malloc(KAPASITAS_GAMBAR_TERKOMPRESI));
    kunciAksesPratinjau = xSemaphoreCreateMutex();
    return penampungGambarWarna != nullptr &&
           penampungGambarTerkompresi != nullptr &&
           penampungGambarKirimWeb != nullptr &&
           kunciAksesPratinjau != nullptr;
}

void inisialisasiJaringanNirkabel() {
    WiFi.mode(WIFI_AP_STA);
    WiFi.setSleep(false);
    WiFi.begin(NAMA_JARINGAN_NIRKABEL, KATA_SANDI_JARINGAN_NIRKABEL);

    unsigned long waktuMulai = millis();
    while (WiFi.status() != WL_CONNECTED && (millis() - waktuMulai) < BATAS_WAKTU_KONEKSI_JARINGAN_MILIDETIK) {
        delay(250);
    }

    int saluranAktif = (WiFi.status() == WL_CONNECTED) ? WiFi.channel() : 1;
    WiFi.softAP(NAMA_TITIK_AKSES_PRATINJAU, KATA_SANDI_TITIK_AKSES_PRATINJAU, saluranAktif);

    if (WiFi.status() == WL_CONNECTED) {
        Serial.print("Pratinjau via hotspot nathanael: http://");
        Serial.println(WiFi.localIP());
    }
    Serial.print("Pratinjau langsung via WiFi SmartParking-Kamera (sandi 12345678): http://");
    Serial.println(WiFi.softAPIP());
}

void tanganiPermintaanHalamanUtama() {
    peladenWebLokal.send_P(200, "text/html", HALAMAN_PRATINJAU_KAMERA);
}

void tanganiPermintaanGambarKamera() {
    size_t panjangSalinan = 0;
    if (xSemaphoreTake(kunciAksesPratinjau, pdMS_TO_TICKS(100)) == pdTRUE) {
        panjangSalinan = panjangGambarTerkompresi;
        if (panjangSalinan > 0) {
            memcpy(penampungGambarKirimWeb, penampungGambarTerkompresi, panjangSalinan);
        }
        xSemaphoreGive(kunciAksesPratinjau);
    }

    if (panjangSalinan == 0) {
        peladenWebLokal.send(503, "text/plain", "Gambar belum tersedia");
        return;
    }

    peladenWebLokal.sendHeader("Cache-Control", "no-store");
    peladenWebLokal.setContentLength(panjangSalinan);
    peladenWebLokal.send(200, "image/jpeg", "");
    peladenWebLokal.sendContent_P(
        reinterpret_cast<const char *>(penampungGambarKirimWeb),
        panjangSalinan
    );
}

void tanganiPermintaanStatusPratinjau() {
    String responStatus = "{\"zona\":[";
    if (xSemaphoreTake(kunciAksesPratinjau, pdMS_TO_TICKS(100)) == pdTRUE) {
        for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
            if (indeksSlot > 0) {
                responStatus += ",";
            }
            responStatus += "{\"x\":";
            responStatus += String(DAFTAR_ZONA_SLOT[indeksSlot].koordinatKiri);
            responStatus += ",\"y\":";
            responStatus += String(DAFTAR_ZONA_SLOT[indeksSlot].koordinatAtas);
            responStatus += ",\"lebar\":";
            responStatus += String(DAFTAR_ZONA_SLOT[indeksSlot].lebarZona);
            responStatus += ",\"tinggi\":";
            responStatus += String(DAFTAR_ZONA_SLOT[indeksSlot].tinggiZona);
            responStatus += ",\"terisi\":";
            responStatus += statusSlotTerisi[indeksSlot] ? "true" : "false";
            responStatus += "}";
        }
        responStatus += "],\"deteksi\":[";
        for (int indeksDeteksi = 0; indeksDeteksi < jumlahDeteksiTerakhir; indeksDeteksi++) {
            if (indeksDeteksi > 0) {
                responStatus += ",";
            }
            responStatus += "{\"kelas\":\"";
            responStatus += String(daftarDeteksiTerakhir[indeksDeteksi].namaKelas);
            responStatus += "\",\"keyakinan\":";
            responStatus += String(daftarDeteksiTerakhir[indeksDeteksi].tingkatKeyakinan, 2);
            responStatus += ",\"x\":";
            responStatus += String(daftarDeteksiTerakhir[indeksDeteksi].posisiHorizontal);
            responStatus += ",\"y\":";
            responStatus += String(daftarDeteksiTerakhir[indeksDeteksi].posisiVertikal);
            responStatus += "}";
        }
        xSemaphoreGive(kunciAksesPratinjau);
    } else {
        responStatus += "],\"deteksi\":[";
    }
    responStatus += "]}";
    peladenWebLokal.send(200, "application/json", responStatus);
}

void tugasPeladenWebPratinjau(void *parameterTugas) {
    (void)parameterTugas;
    for (;;) {
        peladenWebLokal.handleClient();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void inisialisasiPeladenWebPratinjau() {
    peladenWebLokal.on("/", HTTP_GET, tanganiPermintaanHalamanUtama);
    peladenWebLokal.on("/gambar", HTTP_GET, tanganiPermintaanGambarKamera);
    peladenWebLokal.on("/status", HTTP_GET, tanganiPermintaanStatusPratinjau);
    peladenWebLokal.begin();

    xTaskCreatePinnedToCore(
        tugasPeladenWebPratinjau,
        "PeladenWebPratinjau",
        4096,
        nullptr,
        1,
        nullptr,
        0
    );
}

bool inisialisasiProtokolNirkabelLokal() {
    if (esp_now_init() != ESP_OK) {
        return false;
    }

    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        esp_now_peer_info_t informasiPenerima = {};
        memcpy(informasiPenerima.peer_addr, ALAMAT_PENERIMA_SLOT[indeksSlot], 6);
        informasiPenerima.channel = 0;
        informasiPenerima.encrypt = false;

        if (!esp_now_is_peer_exist(ALAMAT_PENERIMA_SLOT[indeksSlot])) {
            if (esp_now_add_peer(&informasiPenerima) != ESP_OK) {
                return false;
            }
        }
    }

    return true;
}

int ambilDataPikselUntukInferensi(size_t posisiAwal, size_t panjangData, float *keluaranPiksel) {
    size_t indeksByte = posisiAwal * JUMLAH_KANAL_WARNA;
    size_t sisaPiksel = panjangData;
    size_t indeksKeluaran = 0;

    while (sisaPiksel != 0) {
        uint32_t nilaiMerah = static_cast<uint32_t>(penampungGambarWarna[indeksByte + 2]) << 16;
        uint32_t nilaiHijau = static_cast<uint32_t>(penampungGambarWarna[indeksByte + 1]) << 8;
        uint32_t nilaiBiru = static_cast<uint32_t>(penampungGambarWarna[indeksByte]);
        keluaranPiksel[indeksKeluaran] = static_cast<float>(nilaiMerah + nilaiHijau + nilaiBiru);

        indeksKeluaran++;
        indeksByte += JUMLAH_KANAL_WARNA;
        sisaPiksel--;
    }

    return 0;
}

bool tangkapGambarKeMemori() {
    camera_fb_t *bingkaiKamera = esp_camera_fb_get();
    if (bingkaiKamera == nullptr) {
        return false;
    }

    if (bingkaiKamera->len <= KAPASITAS_GAMBAR_TERKOMPRESI) {
        if (xSemaphoreTake(kunciAksesPratinjau, pdMS_TO_TICKS(50)) == pdTRUE) {
            memcpy(penampungGambarTerkompresi, bingkaiKamera->buf, bingkaiKamera->len);
            panjangGambarTerkompresi = bingkaiKamera->len;
            xSemaphoreGive(kunciAksesPratinjau);
        }
    }

    bool berhasilKonversi = fmt2rgb888(
        bingkaiKamera->buf,
        bingkaiKamera->len,
        PIXFORMAT_JPEG,
        penampungGambarWarna
    );
    esp_camera_fb_return(bingkaiKamera);

    if (!berhasilKonversi) {
        return false;
    }

    if (LEBAR_BINGKAI_KAMERA != EI_CLASSIFIER_INPUT_WIDTH ||
        TINGGI_BINGKAI_KAMERA != EI_CLASSIFIER_INPUT_HEIGHT) {
        ei::image::processing::resize_image(
            penampungGambarWarna,
            LEBAR_BINGKAI_KAMERA,
            TINGGI_BINGKAI_KAMERA,
            penampungGambarWarna,
            EI_CLASSIFIER_INPUT_WIDTH,
            EI_CLASSIFIER_INPUT_HEIGHT,
            JUMLAH_KANAL_WARNA
        );
    }

    return true;
}

bool apakahTitikDiDalamZona(int posisiHorizontal, int posisiVertikal, const ZonaDeteksiSlot &zona) {
    bool diRentangHorizontal = posisiHorizontal >= zona.koordinatKiri &&
                               posisiHorizontal < (zona.koordinatKiri + zona.lebarZona);
    bool diRentangVertikal = posisiVertikal >= zona.koordinatAtas &&
                             posisiVertikal < (zona.koordinatAtas + zona.tinggiZona);
    return diRentangHorizontal && diRentangVertikal;
}

void evaluasiHasilDeteksi(const ei_impulse_result_t &hasilInferensi) {
    bool terdeteksiMobilKuatPadaBingkaiIni[JUMLAH_SLOT_PARKIR] = {false, false, false, false};
    bool terdeteksiMobilBertahanPadaBingkaiIni[JUMLAH_SLOT_PARKIR] = {false, false, false, false};
    jumlahDeteksiTerakhir = 0;

#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    for (uint32_t indeksKotak = 0; indeksKotak < hasilInferensi.bounding_boxes_count; indeksKotak++) {
        const ei_impulse_result_bounding_box_t kotakDeteksi = hasilInferensi.bounding_boxes[indeksKotak];
        if (kotakDeteksi.value <= 0.0f) {
            continue;
        }

        int posisiTengahHorizontal = static_cast<int>(
            ((kotakDeteksi.x + (kotakDeteksi.width / 2)) * LEBAR_BINGKAI_KAMERA) / EI_CLASSIFIER_INPUT_WIDTH
        );
        int posisiTengahVertikal = static_cast<int>(
            ((kotakDeteksi.y + (kotakDeteksi.height / 2)) * TINGGI_BINGKAI_KAMERA) / EI_CLASSIFIER_INPUT_HEIGHT
        );

        if (jumlahDeteksiTerakhir < JUMLAH_MAKSIMUM_DETEKSI) {
            strncpy(
                daftarDeteksiTerakhir[jumlahDeteksiTerakhir].namaKelas,
                kotakDeteksi.label,
                sizeof(daftarDeteksiTerakhir[jumlahDeteksiTerakhir].namaKelas) - 1
            );
            daftarDeteksiTerakhir[jumlahDeteksiTerakhir].namaKelas[15] = '\0';
            daftarDeteksiTerakhir[jumlahDeteksiTerakhir].tingkatKeyakinan = kotakDeteksi.value;
            daftarDeteksiTerakhir[jumlahDeteksiTerakhir].posisiHorizontal = posisiTengahHorizontal;
            daftarDeteksiTerakhir[jumlahDeteksiTerakhir].posisiVertikal = posisiTengahVertikal;
            jumlahDeteksiTerakhir++;
        }

        if (strcmp(kotakDeteksi.label, "person") == 0) {
            continue;
        }

        if (strcmp(kotakDeteksi.label, "car") != 0 || kotakDeteksi.value < AMBANG_KEYAKINAN_BERTAHAN_MOBIL) {
            continue;
        }

        for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
            if (apakahTitikDiDalamZona(posisiTengahHorizontal, posisiTengahVertikal, DAFTAR_ZONA_SLOT[indeksSlot])) {
                terdeteksiMobilBertahanPadaBingkaiIni[indeksSlot] = true;
                if (kotakDeteksi.value >= AMBANG_KEYAKINAN_MOBIL) {
                    terdeteksiMobilKuatPadaBingkaiIni[indeksSlot] = true;
                }
            }
        }
    }
#endif

    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        if (!statusSlotTerisi[indeksSlot]) {
            if (terdeteksiMobilKuatPadaBingkaiIni[indeksSlot]) {
                if (penghitungBingkaiMobil[indeksSlot] < JUMLAH_BINGKAI_KONFIRMASI_MOBIL) {
                    penghitungBingkaiMobil[indeksSlot]++;
                }
                if (penghitungBingkaiMobil[indeksSlot] >= JUMLAH_BINGKAI_KONFIRMASI_MOBIL) {
                    statusSlotTerisi[indeksSlot] = true;
                    penghitungBingkaiKosong[indeksSlot] = 0;
                }
            } else {
                penghitungBingkaiMobil[indeksSlot] = 0;
            }
        } else {
            if (terdeteksiMobilBertahanPadaBingkaiIni[indeksSlot]) {
                penghitungBingkaiKosong[indeksSlot] = 0;
            } else {
                if (penghitungBingkaiKosong[indeksSlot] < JUMLAH_BINGKAI_KONFIRMASI_KOSONG) {
                    penghitungBingkaiKosong[indeksSlot]++;
                }
                if (penghitungBingkaiKosong[indeksSlot] >= JUMLAH_BINGKAI_KONFIRMASI_KOSONG) {
                    statusSlotTerisi[indeksSlot] = false;
                    penghitungBingkaiMobil[indeksSlot] = 0;
                    penghitungBingkaiKosong[indeksSlot] = 0;
                }
            }
        }
    }
}

void kirimStatusKeSemuaPenerima() {
    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        PaketDataParkir paketPengiriman;
        paketPengiriman.adaBarang = statusSlotTerisi[indeksSlot];
        paketPengiriman.jarakCm = statusSlotTerisi[indeksSlot]
                                      ? JARAK_SIMULASI_TERISI_SENTIMETER
                                      : JARAK_SIMULASI_KOSONG_SENTIMETER;

        esp_now_send(
            ALAMAT_PENERIMA_SLOT[indeksSlot],
            reinterpret_cast<const uint8_t *>(&paketPengiriman),
            sizeof(paketPengiriman)
        );
    }
}

bool apakahAdaPerubahanStatusUntukServer() {
    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        if (statusSlotTerisi[indeksSlot] != statusSlotTersinkronisasi[indeksSlot]) {
            return true;
        }
    }
    return false;
}

String bangunMuatanDataServer() {
    String muatanData = "{\"slots\":[";
    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        if (indeksSlot > 0) {
            muatanData += ",";
        }
        float jarakSimulasi = statusSlotTerisi[indeksSlot]
                                  ? JARAK_SIMULASI_TERISI_SENTIMETER
                                  : JARAK_SIMULASI_KOSONG_SENTIMETER;
        muatanData += "{\"slot_number\":";
        muatanData += String(indeksSlot + 1);
        muatanData += ",\"is_occupied\":";
        muatanData += statusSlotTerisi[indeksSlot] ? "true" : "false";
        muatanData += ",\"distance_cm\":";
        muatanData += String(jarakSimulasi, 1);
        muatanData += "}";
    }
    muatanData += "]}";
    return muatanData;
}

void kirimSinkronisasiKeServer() {
    if (WiFi.status() != WL_CONNECTED) {
        return;
    }

    WiFiClientSecure klienJaringanAman;
    klienJaringanAman.setInsecure();

    HTTPClient klienProtokolWeb;
    if (!klienProtokolWeb.begin(klienJaringanAman, ALAMAT_SERVER_PARKIR)) {
        return;
    }

    klienProtokolWeb.setTimeout(3000);
    klienProtokolWeb.addHeader("Content-Type", "application/json");
    klienProtokolWeb.addHeader("x-api-key", KUNCI_OTENTIKASI_SERVER);

    String muatanData = bangunMuatanDataServer();
    int kodeResponServer = klienProtokolWeb.POST(muatanData);
    klienProtokolWeb.end();

    waktuKirimServerTerakhir = millis();

    if (kodeResponServer >= 200 && kodeResponServer < 300) {
        for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
            statusSlotTersinkronisasi[indeksSlot] = statusSlotTerisi[indeksSlot];
        }
        sinkronisasiAwalSelesai = true;
    }
}

void tanganiPengirimanKeServer() {
    unsigned long waktuSekarang = millis();
    unsigned long selisihWaktu = waktuSekarang - waktuKirimServerTerakhir;
    bool adaPerubahanStatus = apakahAdaPerubahanStatusUntukServer();
    bool sudahLewatJedaPerubahan = selisihWaktu >= JEDA_PERUBAHAN_STATUS_MILIDETIK;
    bool sudahWaktunyaDetakJantung = selisihWaktu >= INTERVAL_DETAK_JANTUNG_MILIDETIK;

    if (!sinkronisasiAwalSelesai || (adaPerubahanStatus && sudahLewatJedaPerubahan) || sudahWaktunyaDetakJantung) {
        kirimSinkronisasiKeServer();
    }
}

void tampilkanStatusKeSerial() {
    Serial.print("Status Slot -> ");
    for (int indeksSlot = 0; indeksSlot < JUMLAH_SLOT_PARKIR; indeksSlot++) {
        Serial.print("Slot ");
        Serial.print(indeksSlot + 1);
        Serial.print(": ");
        Serial.print(statusSlotTerisi[indeksSlot] ? "TERISI" : "KOSONG");
        if (indeksSlot < JUMLAH_SLOT_PARKIR - 1) {
            Serial.print(" | ");
        }
    }
    Serial.println();
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("Memulai sistem Smart Parking ESP32-S3...");

    Serial.println("Tahap 1: Inisialisasi kamera...");
    if (!inisialisasiKamera()) {
        Serial.println("Gagal inisialisasi kamera");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("Tahap 2: Inisialisasi jaringan nirkabel...");
    inisialisasiJaringanNirkabel();
    inisialisasiPeladenWebPratinjau();

    Serial.println("Tahap 3: Inisialisasi protokol lokal...");
    if (!inisialisasiProtokolNirkabelLokal()) {
        Serial.println("Gagal inisialisasi protokol lokal");
    }

    Serial.println("Tahap 4: Kirim status awal...");
    kirimStatusKeSemuaPenerima();
    tanganiPengirimanKeServer();
    Serial.println("Sistem siap berjalan.");
}

void loop() {
    if (!tangkapGambarKeMemori()) {
        return;
    }

    ei::signal_t sinyalMasukan;
    sinyalMasukan.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    sinyalMasukan.get_data = &ambilDataPikselUntukInferensi;

    ei_impulse_result_t hasilInferensi = {0};
    EI_IMPULSE_ERROR statusInferensi = run_classifier(&sinyalMasukan, &hasilInferensi, false);
    if (statusInferensi != EI_IMPULSE_OK) {
        return;
    }

    if (xSemaphoreTake(kunciAksesPratinjau, pdMS_TO_TICKS(50)) == pdTRUE) {
        evaluasiHasilDeteksi(hasilInferensi);
        xSemaphoreGive(kunciAksesPratinjau);
    } else {
        evaluasiHasilDeteksi(hasilInferensi);
    }
    kirimStatusKeSemuaPenerima();
    tampilkanStatusKeSerial();
    tanganiPengirimanKeServer();
}
