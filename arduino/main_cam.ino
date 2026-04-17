// ═══════════════════════════════════════════════════════
// main_cam.ino — ESP32-CAM
// Rôle : capture + traitement vision + envoi résultat UART
// ═══════════════════════════════════════════════════════
#include <Arduino.h>
#include "esp_camera.h"
#include "vision.h"

// ── Pins caméra AI Thinker ────────────────────────────
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

// ── UART vers ESP32 classique ─────────────────────────
// GPIO1 = TX natif de l'ESP32-CAM
// Brancher sur GPIO16 (RX) de l'ESP32 classique
// GND commun obligatoire
#define UART_BAUD 9600  // baud rate faible = plus fiable sur câble long

// ── Commandes reçues depuis l'ESP32 classique ─────────
#define CMD_CALIBRATE 'C'  // calibrer avec 1 pilule
#define CMD_COUNT     'L'  // compter le lot

// ── Réponses envoyées vers l'ESP32 classique ──────────
// "OK_CALIB:2840\n"  → calibration OK, ref_area=2840
// "ERR_CALIB\n"      → calibration échouée
// "COUNT:17\n"       → résultat du comptage
// "ERR_COUNT\n"      → comptage échoué

// ─────────────────────────────────────────────────────
void initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size   = FRAMESIZE_QVGA;  // 320x240
    config.jpeg_quality = 12;
    config.fb_count     = 1;

    if (esp_camera_init(&config) != ESP_OK) {
        // Signale l'erreur à l'ESP32 classique via UART
        Serial.println("ERR_CAM");
        while (true) delay(1000);
    }
}

// ─────────────────────────────────────────────────────
void setup() {
    // Serial = UART0 (GPIO1 TX / GPIO3 RX)
    // C'est la même UART que le port USB — donc pas de
    // Serial Monitor pendant le fonctionnement normal.
    // Pour debugger, utiliser Serial.print avant de
    // connecter l'ESP32 classique.
    Serial.begin(UART_BAUD);
    delay(500);

    initCamera();

    // Signale que la CAM est prête
    Serial.println("READY");
}

// ─────────────────────────────────────────────────────
void loop() {
    if (!Serial.available()) return;

    char cmd = Serial.read();
    while (Serial.available()) Serial.read();  // vide le buffer

    if (cmd == CMD_CALIBRATE) {
        // ── Calibration ──────────────────────────────
        bool ok = calibrate();  // vision.h
        if (ok) {
            // Envoie la ref_area pour confirmation
            Serial.print("OK_CALIB:");
            Serial.println(ref_area);
        } else {
            Serial.println("ERR_CALIB");
        }

    } else if (cmd == CMD_COUNT) {
        // ── Comptage ─────────────────────────────────
        int n = processLot();  // vision.h
        if (n < 0) {
            Serial.println("ERR_COUNT");
        } else {
            Serial.print("COUNT:");
            Serial.println(n);
        }
    }
    // Toute autre commande est ignorée silencieusement
}
