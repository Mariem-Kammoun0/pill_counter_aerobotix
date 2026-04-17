#pragma once
#include <Arduino.h>
#include "esp_camera.h"

// QVGA = 320x240 : bon compromis vitesse/précision pour ESP32
#define IMG_W  320
#define IMG_H  240
#define IMG_SZ (IMG_W * IMG_H)  // nombre total de pixels

#define MIN_AREA 150

// ── Buffers statiques ─────────────────────────────────────────────────────────
static uint8_t  gray[IMG_SZ];
static uint8_t  mask_buf[IMG_SZ];
static uint8_t  tmp_buf[IMG_SZ];   
static uint16_t stackX[IMG_SZ];    // pile X pour flood fill
static uint16_t stackY[IMG_SZ];    // pile Y pour flood fill
 
// ── Référence ─────────────────────────────────────────────────────────────────
// Surface d'une pilule en px², calculée lors de la calibration
static int ref_area = 0;

// ══════════════════════════════════════════════════════════════════════════════
// ÉTAPE 1 — CAPTURE GRAYSCALE
// → pas besoin de conversion RGB→Gray, la caméra le fait en hardware
 
bool captureGray() {
    camera_fb_t *fb = esp_camera_fb_get(); 

    if (!fb) {
        Serial.println("[VISION] Capture failed");
        return false;
    }

    memcpy(gray, fb->buf, IMG_SZ);
    esp_camera_fb_return(fb);  // libère la frame (obligatoire sinon mémoire pleine)
    return true;
}

}
 
// ══════════════════════════════════════════════════════════════════════════════
// ÉTAPE 2 — SEUILLAGE OTSU
// le fond (blanc) des pilules (sombres)

 
uint8_t computeOtsu() {
    // 1. Histogramme 
    uint32_t hist[256] = {0};
    for (int i = 0; i < IMG_SZ; i++)
        hist[gray[i]]++;
 
    // 2. Formule Otsu 
    uint32_t total = IMG_SZ;
    float sum = 0;
    for (int i = 0; i < 256; i++)
        sum += i * hist[i];
 
    float sumB = 0;   // somme pondérée côté fond (below threshold)
    float wB   = 0;   // poids (nombre de pixels) côté fond
    float maxVar = 0;
    uint8_t threshold = 0;
 
    for (int t = 0; t < 256; t++) {
        wB += hist[t];               // ajoute les pixels de valeur t au fond
        if (wB == 0) continue;       // pas encore de pixels de ce côté
        float wF = total - wB;       // pixels restants = côté objet
        if (wF == 0) break;          // tous les pixels sont dans le fond
 
        sumB += t * hist[t];
        float mB  = sumB / wB;             // moyenne du fond
        float mF  = (sum - sumB) / wF;     // moyenne des objets
        float var = wB * wF * (mB - mF) * (mB - mF);  // variance inter-classe
 
        if (var > maxVar) {
            maxVar    = var;
            threshold = t;  // meilleur seuil jusqu'ici
        }
    }
    Serial.printf("[VISION] Otsu threshold: %d\n", threshold);
    return threshold;
}

void applyThreshold(uint8_t t) {
    for (int i = 0; i < IMG_SZ; i++)
        mask_buf[i] = (gray[i] < t) ? 255 : 0;
}


// ══════════════════════════════════════════════════════════════════════════════
// ÉTAPE 3 — NETTOYAGE DU MASQUE (Open morphologique)
// ══════════════════════════════════════════════════════════════════════════════
// Open = erode puis dilate
// → erode  : rétrécit les formes, supprime le bruit isolé
// → dilate : regonfle les formes à leur taille originale
 
// Accès pixel via coordonnées 2D → index 1D
inline int px(int x, int y) { return y * IMG_W + x; }
 
// Érosion : un pixel reste blanc seulement si ses 4 voisins sont blancs
void erode() {
    memset(tmp_buf, 0, IMG_SZ);  // commence avec tout noir
    for (int y = 1; y < IMG_H - 1; y++) {
        for (int x = 1; x < IMG_W - 1; x++) {
            if (mask_buf[px(x,y)]   == 255 &&   // pixel central
                mask_buf[px(x-1,y)] == 255 &&   // voisin gauche
                mask_buf[px(x+1,y)] == 255 &&   // voisin droit
                mask_buf[px(x,y-1)] == 255 &&   // voisin haut
                mask_buf[px(x,y+1)] == 255)      // voisin bas
                tmp_buf[px(x,y)] = 255;
        }
    }
    memcpy(mask_buf, tmp_buf, IMG_SZ);  // résultat → mask_buf
}

void dilate() {
    memset(tmp_buf, 0, IMG_SZ);
    for (int y = 1; y < IMG_H - 1; y++) {
        for (int x = 1; x < IMG_W - 1; x++) {
            if (mask_buf[px(x,y)]   == 255 ||
                mask_buf[px(x-1,y)] == 255 ||
                mask_buf[px(x+1,y)] == 255 ||
                mask_buf[px(x,y-1)] == 255 ||
                mask_buf[px(x,y+1)] == 255)
                tmp_buf[px(x,y)] = 255;
        }
    }
    memcpy(mask_buf, tmp_buf, IMG_SZ);
}

// ══════════════════════════════════════════════════════════════════════════════
// ÉTAPE 4 — FLOOD FILL (détection de blobs)
// Flood fill itératif (pas récursif → évite le stack overflow sur ESP32)
// Part d'un pixel blanc, colorie tout le blob en noir, retourne sa surface
 
int floodFill(int startX, int startY) {
    int area = 0;
    int top  = 0;
 
    // Empile le pixel de départ
    stackX[top] = startX;
    stackY[top] = startY;
    top++;
    mask_buf[px(startX, startY)] = 0;  // marque comme visité (noir)
 
    // Directions : droite, gauche, bas, haut
    const int dx[] = {1, -1, 0,  0};
    const int dy[] = {0,  0, 1, -1};
 
    while (top > 0) {
        top--;
        int x = stackX[top];
        int y = stackY[top];
        area++;  // ce pixel fait partie du blob
 
        // Explore les 4 voisins
        for (int d = 0; d < 4; d++) {
            int nx = x + dx[d];
            int ny = y + dy[d];
            // Vérifie les bords et que le voisin est blanc (non visité)
            if (nx >= 0 && nx < IMG_W &&
                ny >= 0 && ny < IMG_H &&
                mask_buf[px(nx, ny)] == 255) {
                mask_buf[px(nx, ny)] = 0;  // marque visité
                stackX[top] = nx;
                stackY[top] = ny;
                top++;
            }
        }
    }
    return area;  // surface du blob en px²
}

int countPills() {
    int total = 0;
    for (int y = 0; y < IMG_H; y++) {
        for (int x = 0; x < IMG_W; x++) {
            if (mask_buf[px(x, y)] == 255) {       // nouveau blob trouvé
                int area = floodFill(x, y);         // mesure sa surface
                if (area > MIN_AREA) {              // ignore le bruit
                    int n = max(1, (int)round((float)area / ref_area));
                    total += n;
                    Serial.printf("[VISION] Blob area=%d → %d pilule(s)\n", area, n);
                }
            }
        }
    }
    return total;
}
 
// ══════════════════════════════════════════════════════════════════════════════
// FONCTIONS PUBLIQUES (appelées depuis main.ino)

// Calibration : capture 1 pilule et mesure sa surface → stockée dans ref_area
// Retourne true si succès

bool calibrate() {
    if (!captureGray()) return false;
    
    uint8_t t = computeOtsu();
    applyThreshold(t);
    cleanMask();
 
    // Cherche le plus grand blob = la pilule de référence
    int maxArea = 0;
    for (int y = 0; y < IMG_H; y++) {
        for (int x = 0; x < IMG_W; x++) {
            if (mask_buf[px(x, y)] == 255) {
                int area = floodFill(x, y);
                if (area > maxArea) maxArea = area;
            }
        }
    }
 
    if (maxArea < MIN_AREA) {
        Serial.println("[VISION] Calibration failed: no pill detected");
        return false;
    }
 
    ref_area = maxArea;
    Serial.printf("[VISION] Calibration OK: ref_area = %d px²\n", ref_area);
    return true;
}
 
// Comptage : capture le lot et retourne le nombre estimé de pilules
// Retourne -1 si erreur
int processLot() {
    if (ref_area == 0) {
        Serial.println("[VISION] Error: calibrate first!");
        return -1;
    }
    if (!captureGray()) return -1;
    uint8_t t = computeOtsu();
    applyThreshold(t);
    cleanMask();
    int n = countPills();
    Serial.printf("[VISION] Total: %d pilules\n", n);
    return n;
}
