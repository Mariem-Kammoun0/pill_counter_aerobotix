// ═══════════════════════════════════════════════════════
// main_esp.ino — ESP32 classique
// Rôle : interface utilisateur (bouton + TFT) + UART
// ═══════════════════════════════════════════════════════
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include "display.h"

// ── Pins TFT ILI9341 ─────────────────────────────────
#define TFT_CS   5
#define TFT_DC   4
#define TFT_MOSI 23
#define TFT_CLK  18
#define TFT_RST  22

// ── Bouton ────────────────────────────────────────────
#define BTN_PIN 16

// ── UART vers ESP32-CAM ───────────────────────────────
// GPIO17 (TX2) → GPIO3 (RX) de l'ESP32-CAM
// GPIO16 (RX2) → GPIO1 (TX) de l'ESP32-CAM
// GND commun obligatoire
#define CAM_SERIAL  Serial2
#define UART_BAUD   9600
#define CAM_TIMEOUT 8000  // ms max pour attendre la réponse

// ── Commandes envoyées à l'ESP32-CAM ─────────────────
#define CMD_CALIBRATE 'C'
#define CMD_COUNT     'L'

// ── Objet TFT ────────────────────────────────────────
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_MOSI, TFT_CLK, TFT_RST);

// ── Machine à états ───────────────────────────────────
typedef enum {
    STATE_WAIT_CAM,     // attend que la CAM soit prête
    STATE_WELCOME,
    STATE_CALIB_READY,
    STATE_CALIBRATING,
    STATE_CALIB_OK,
    STATE_CALIB_FAIL,
    STATE_LOT_READY,
    STATE_COUNTING,
    STATE_RESULT,
    STATE_ERROR
} State;

State currentState = STATE_WAIT_CAM;
int   pillCount    = 0;
int   lastRefArea  = 0;  // mémorisé pour affichage debug

// ── Bouton ────────────────────────────────────────────
void waitForButton() {
    while (digitalRead(BTN_PIN) == HIGH) delay(10);
    delay(50);
    while (digitalRead(BTN_PIN) == LOW)  delay(10);
    delay(50);
}

// ── Communication UART avec l'ESP32-CAM ──────────────
// Envoie une commande et attend la réponse
// Retourne la ligne reçue, ou "" si timeout
String sendCommand(char cmd) {
    // Vide le buffer avant d'envoyer
    while (CAM_SERIAL.available()) CAM_SERIAL.read();

    CAM_SERIAL.write(cmd);

    // Attend la réponse jusqu'à timeout
    unsigned long start = millis();
    while (!CAM_SERIAL.available()) {
        if (millis() - start > CAM_TIMEOUT) return "";
        delay(10);
    }
    delay(50);  // laisse le temps à la ligne complète d'arriver
    return CAM_SERIAL.readStringUntil('\n');
}

// Attend que la CAM envoie "READY" au démarrage
bool waitForCamReady() {
    unsigned long start = millis();
    while (millis() - start < 10000) {  // 10s max
        if (CAM_SERIAL.available()) {
            String line = CAM_SERIAL.readStringUntil('\n');
            line.trim();
            if (line == "READY") return true;
            if (line == "ERR_CAM") return false;
        }
        delay(100);
    }
    return false;
}

// ── Setup ─────────────────────────────────────────────
void setup() {
    pinMode(BTN_PIN, INPUT_PULLUP);

    // UART vers ESP32-CAM (Serial2 = GPIO16 RX / GPIO17 TX)
    CAM_SERIAL.begin(UART_BAUD, SERIAL_8N1, 16, 17);

    // TFT
    tft.begin();
    tft.setRotation(2);

    // Écran d'attente pendant init CAM
    showProcessing("Initialisation");
    currentState = STATE_WAIT_CAM;
}

// ── Loop — Machine à états ────────────────────────────
void loop() {
    switch (currentState) {

        // ── Attente démarrage CAM ─────────────────────
        case STATE_WAIT_CAM: {
            bool ready = waitForCamReady();
            if (ready) {
                showWelcome();
                currentState = STATE_WELCOME;
            } else {
                showError("Camera non detectee");
                currentState = STATE_ERROR;
            }
            break;
        }

        // ── Accueil ───────────────────────────────────
        case STATE_WELCOME:
            waitForButton();
            showCalibReady();
            currentState = STATE_CALIB_READY;
            break;

        // ── Prêt à calibrer ───────────────────────────
        case STATE_CALIB_READY:
            waitForButton();
            showProcessing("Calibration...");
            currentState = STATE_CALIBRATING;
            break;

        // ── Calibration ───────────────────────────────
        case STATE_CALIBRATING: {
            String resp = sendCommand(CMD_CALIBRATE);
            resp.trim();

            if (resp.startsWith("OK_CALIB:")) {
                // Extrait la ref_area de "OK_CALIB:2840"
                lastRefArea = resp.substring(9).toInt();
                showCalibOK();
                currentState = STATE_CALIB_OK;
            } else {
                // ERR_CALIB ou timeout
                showCalibFail();
                currentState = STATE_CALIB_FAIL;
            }
            break;
        }

        // ── Calibration OK ────────────────────────────
        case STATE_CALIB_OK:
            waitForButton();
            showLotReady();
            currentState = STATE_LOT_READY;
            break;

        // ── Calibration échouée ───────────────────────
        case STATE_CALIB_FAIL:
            waitForButton();
            showCalibReady();
            currentState = STATE_CALIB_READY;
            break;

        // ── Prêt à compter ────────────────────────────
        case STATE_LOT_READY:
            waitForButton();
            showProcessing("Comptage...");
            currentState = STATE_COUNTING;
            break;

        // ── Comptage ──────────────────────────────────
        case STATE_COUNTING: {
            String resp = sendCommand(CMD_COUNT);
            resp.trim();

            if (resp.startsWith("COUNT:")) {
                // Extrait le nombre de "COUNT:17"
                pillCount = resp.substring(6).toInt();
                showResult(pillCount);
                currentState = STATE_RESULT;
            } else {
                // ERR_COUNT ou timeout
                showError("Comptage echoue");
                currentState = STATE_ERROR;
            }
            break;
        }

        // ── Résultat ──────────────────────────────────
        case STATE_RESULT:
            waitForButton();
            showWelcome();
            currentState = STATE_WELCOME;
            break;

        // ── Erreur ────────────────────────────────────
        case STATE_ERROR:
            waitForButton();
            showProcessing("Initialisation");
            currentState = STATE_WAIT_CAM;  // retente l'init
            break;
    }
}
