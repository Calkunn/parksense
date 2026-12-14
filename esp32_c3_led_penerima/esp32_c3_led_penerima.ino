#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

constexpr int PIN_LAMPU_HIJAU = 4;
constexpr char NAMA_JARINGAN_ACUAN[] = "dhea1";
constexpr int SALURAN_CADANGAN = 1;
constexpr unsigned long INTERVAL_CETAK_IDENTITAS_MILIDETIK = 3000UL;

struct PaketDataParkir {
    bool adaBarang;
    float jarakCm;
};

volatile bool statusSlotTerisiSaatIni = false;
volatile float jarakTerakhirSentimeter = 100.0f;
volatile bool adaPaketBaruMasuk = false;
int saluranNirkabelAktif = SALURAN_CADANGAN;
unsigned long waktuCetakIdentitasTerakhir = 0;

void perbaruiLampuIndikator(bool terisi) {
    digitalWrite(PIN_LAMPU_HIJAU, terisi ? LOW : HIGH);
}

void prosesPaketMasuk(const uint8_t *dataMasuk, int panjangData) {
    if (panjangData != sizeof(PaketDataParkir)) {
        return;
    }

    PaketDataParkir paketDiterima;
    memcpy(&paketDiterima, dataMasuk, sizeof(PaketDataParkir));
    statusSlotTerisiSaatIni = paketDiterima.adaBarang;
    jarakTerakhirSentimeter = paketDiterima.jarakCm;
    adaPaketBaruMasuk = true;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void tanganiDataMasukNirkabel(const esp_now_recv_info_t *informasiPengirim, const uint8_t *dataMasuk, int panjangData) {
    (void)informasiPengirim;
    prosesPaketMasuk(dataMasuk, panjangData);
}
#else
void tanganiDataMasukNirkabel(const uint8_t *alamatPengirim, const uint8_t *dataMasuk, int panjangData) {
    (void)alamatPengirim;
    prosesPaketMasuk(dataMasuk, panjangData);
}
#endif

int cariSaluranJaringanAcuan() {
    int jumlahJaringan = WiFi.scanNetworks();
    for (int indeksJaringan = 0; indeksJaringan < jumlahJaringan; indeksJaringan++) {
        if (WiFi.SSID(indeksJaringan) == NAMA_JARINGAN_ACUAN) {
            int saluranDitemukan = WiFi.channel(indeksJaringan);
            WiFi.scanDelete();
            return saluranDitemukan;
        }
    }
    WiFi.scanDelete();
    return SALURAN_CADANGAN;
}

void cetakIdentitasPerangkat() {
    Serial.print("Alamat MAC Penerima: ");
    Serial.print(WiFi.macAddress());
    Serial.print(" | Saluran Nirkabel Aktif: ");
    Serial.println(saluranNirkabelAktif);
}

void setup() {
    Serial.begin(115200);
    delay(1500);

    pinMode(PIN_LAMPU_HIJAU, OUTPUT);
    perbaruiLampuIndikator(false);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    saluranNirkabelAktif = cariSaluranJaringanAcuan();
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(saluranNirkabelAktif, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    cetakIdentitasPerangkat();

    if (esp_now_init() != ESP_OK) {
        Serial.println("Gagal inisialisasi protokol lokal");
        return;
    }

    esp_now_register_recv_cb(tanganiDataMasukNirkabel);
}

void loop() {
    unsigned long waktuSekarang = millis();
    if (waktuSekarang - waktuCetakIdentitasTerakhir >= INTERVAL_CETAK_IDENTITAS_MILIDETIK) {
        waktuCetakIdentitasTerakhir = waktuSekarang;
        cetakIdentitasPerangkat();
    }

    if (adaPaketBaruMasuk) {
        adaPaketBaruMasuk = false;
        bool terisi = statusSlotTerisiSaatIni;
        float jarak = jarakTerakhirSentimeter;

        perbaruiLampuIndikator(terisi);

        Serial.print("Diterima -> Status: ");
        Serial.print(terisi ? "TERISI (HIJAU MATI)" : "KOSONG (HIJAU NYALA)");
        Serial.print(" | Jarak: ");
        Serial.print(jarak, 1);
        Serial.println(" cm");
    }
    delay(10);
}
