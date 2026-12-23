/*
 * LIDAR viewer - RPLidar A1
 * Angles gérés nativement de 0° à 360°.
 *
 * Repère :
 *   0°   = Droite
 *  90°   = Bas
 * 180°   = Gauche
 * 270°   = Haut
 *
 * Pour afficher tout le bas : zone de 90.0f à 270.0f.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

#include <SDL2/SDL.h>

#include <vector>
#include <algorithm>
#include <stdint.h>

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif

using namespace sl;

// ---- PARAMETRES ----
static const char* SERIAL_PORT = "/dev/ttyUSB0";
static const sl_u32 BAUDRATE = 115200;

static const int WIN_SIZE = 800;
static float range_mm = 3000.0f;
static const float RING_STEP_MM = 500.0f;

// Plage angulaire en [0, 360] : Tout le bas = 90° à 270°
static const float ANGLE_MIN_DEG = 270.0f;
static const float ANGLE_MAX_DEG = 90.0f;

// Apprentissage du décor fixe
static const int CALIBRATION_SCANS = 5;
static const float ANGLE_BIN_DEG = 1.0f;
static const float STATIC_TOLERANCE_MM = 80.0f;

// Durée de rémanence des points rouges (en ms)
static const uint32_t DYNAMIC_LIFETIME_MS = 20000;

// Filtre bruit
static const float MIN_VALID_DISTANCE_MM = 80.0f;


struct DynamicPoint
{
    float x_mm;
    float y_mm;
    uint32_t timestamp_ms;
};


static void draw_circle(SDL_Renderer* r, int cx, int cy, float radius_px)
{
    const int SEG = 90;

    for (int i = 0; i < SEG; ++i) {
        float a1 = 2.0f * (float)M_PI * i / SEG;
        float a2 = 2.0f * (float)M_PI * (i + 1) / SEG;

        SDL_RenderDrawLine(
            r,
            cx + (int)(radius_px * cosf(a1)),
            cy + (int)(radius_px * sinf(a1)),
            cx + (int)(radius_px * cosf(a2)),
            cy + (int)(radius_px * sinf(a2))
        );
    }
}


static int angle_to_bin(float angle_deg)
{
    float offset_angle;

    if (angle_deg >= 270.0f) {
        offset_angle = angle_deg - 270.0f; // 270° -> 0°, 360° -> 90°
    } else {
        offset_angle = angle_deg + 90.0f;  // 0° -> 90°, 90° -> 180°
    }

    return (int)(offset_angle / ANGLE_BIN_DEG);
}


static bool angle_is_valid(float angle_deg)
{
    return (angle_deg >= 270.0f || angle_deg <= 90.0f);
}


int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;

    ILidarDriver* drv = *createLidarDriver();

    if (!drv) {
        fprintf(stderr, "Erreur: memoire insuffisante\n");
        return -1;
    }

    printf("Connexion sur %s...\n", SERIAL_PORT);
    IChannel* channel = *createSerialPortChannel(SERIAL_PORT, BAUDRATE);

    if (!channel || SL_IS_FAIL(drv->connect(channel))) {
        fprintf(stderr, "Erreur de connexion serie.\n");
        delete drv;
        return -1;
    }

    drv->setMotorSpeed();

    if (SL_IS_FAIL(drv->startScan(0, 1))) {
        fprintf(stderr, "Erreur: impossible de lancer le scan\n");
        delete drv;
        return -1;
    }

    usleep(1000 * 1000);

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        drv->stop();
        drv->setMotorSpeed(0);
        delete drv;
        return -1;
    }

    SDL_Window* window = SDL_CreateWindow(
        "LIDAR [0 - 360]",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        WIN_SIZE,
        WIN_SIZE,
        0
    );

    SDL_Renderer* renderer = window ? SDL_CreateRenderer(window, -1, 0) : NULL;

    const int cx = WIN_SIZE / 2;
    const int cy = WIN_SIZE / 2;

    const int NUM_BINS = 180;

    std::vector<float> baseline_sum(NUM_BINS, 0.0f);
    std::vector<int> baseline_count(NUM_BINS, 0);

    int calibration_scan = 0;
    std::vector<DynamicPoint> dynamic_points;

    bool running = true;
    bool calibrated = false;

    while (running) {

        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
            if (e.type == SDL_KEYDOWN) {
                SDL_Keycode k = e.key.keysym.sym;
                if (k == SDLK_ESCAPE) running = false;
                if (k == SDLK_PLUS || k == SDLK_KP_PLUS || k == SDLK_EQUALS) range_mm *= 0.8f;
                if (k == SDLK_MINUS || k == SDLK_KP_MINUS) range_mm *= 1.25f;
                if (range_mm < 300.0f) range_mm = 300.0f;
                if (range_mm > 12000.0f) range_mm = 12000.0f;
            }
        }

        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = _countof(nodes);

        sl_result ans = drv->grabScanDataHq(nodes, count, 0);
        if (SL_IS_FAIL(ans)) continue;

        drv->ascendScanData(nodes, count);

        // --- CALIBRATION ---
        if (!calibrated) {
            for (size_t i = 0; i < count; ++i) {
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                if (dist_mm < MIN_VALID_DISTANCE_MM || dist_mm > range_mm) continue;

                // Extraction de l'angle [0.0, 360.0]
                float angle_deg = nodes[i].angle_z_q14 * 360.0f / 65536.0f;

                if (!angle_is_valid(angle_deg)) continue;

                int bin = angle_to_bin(angle_deg);
                if (bin >= 0 && bin < NUM_BINS) {
                    baseline_sum[bin] += dist_mm;
                    baseline_count[bin]++;
                }
            }

            calibration_scan++;
            if (calibration_scan >= CALIBRATION_SCANS) calibrated = true;
        }

        // --- AFFICHAGE DE FOND ---
        float scale = (WIN_SIZE / 2 - 10) / range_mm;

        SDL_SetRenderDrawColor(renderer, 15, 15, 20, 255);
        SDL_RenderClear(renderer);

        SDL_SetRenderDrawColor(renderer, 60, 60, 70, 255);
        for (float r = RING_STEP_MM; r <= range_mm; r += RING_STEP_MM) {
            draw_circle(renderer, cx, cy, r * scale);
        }

        SDL_RenderDrawLine(renderer, 0, cy, WIN_SIZE, cy);
        SDL_RenderDrawLine(renderer, cx, 0, cx, WIN_SIZE);

        int moving_count = 0;

        if (!calibrated) {
            // Affichage orange pendant l'apprentissage
            SDL_SetRenderDrawColor(renderer, 255, 180, 0, 255);

            for (size_t i = 0; i < count; ++i) {
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                if (dist_mm < MIN_VALID_DISTANCE_MM || dist_mm > range_mm) continue;

                float angle_deg = nodes[i].angle_z_q14 * 360.0f / 65536.0f;
                if (!angle_is_valid(angle_deg)) continue;

                float angle_rad = angle_deg * (float)M_PI / 180.0f;
                float raw_x = dist_mm * cosf(angle_rad);
                float raw_y = dist_mm * sinf(angle_rad);
                
                float x = -raw_y;
                float y = raw_x;

                SDL_Rect pt = { cx + (int)(x * scale) - 1, cy + (int)(y * scale) - 1, 2, 2 };
                SDL_RenderFillRect(renderer, &pt);
            }
        } else {
            uint32_t now = SDL_GetTicks();

            // 1. DÉCOR FIXE (VERT)
            SDL_SetRenderDrawColor(renderer, 0, 220, 80, 255);
            for (int b = 0; b < NUM_BINS; ++b) {
                if (baseline_count[b] > 0) {
                    float baseline_dist = baseline_sum[b] / (float)baseline_count[b];
                    float angle_deg = ANGLE_MIN_DEG + b * ANGLE_BIN_DEG;
                    float angle_rad = angle_deg * (float)M_PI / 180.0f;

                    float x = baseline_dist * cosf(angle_rad);
                    float y = baseline_dist * sinf(angle_rad);

                    SDL_Rect pt = { cx + (int)(x * scale) - 1, cy + (int)(y * scale) - 1, 2, 2 };
                    SDL_RenderFillRect(renderer, &pt);
                }
            }

            // 2. NETTOYAGE DES POINTS ANCIENS
            dynamic_points.erase(
                std::remove_if(
                    dynamic_points.begin(),
                    dynamic_points.end(),
                    [now](const DynamicPoint& p) {
                        return (uint32_t)(now - p.timestamp_ms) >= DYNAMIC_LIFETIME_MS;
                    }
                ),
                dynamic_points.end()
            );

            // 3. DÉTECTION DES NOUVEAUX POINTS MOBILES
            for (size_t i = 0; i < count; ++i) {
                float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
                if (dist_mm < MIN_VALID_DISTANCE_MM || dist_mm > range_mm) continue;

                float angle_deg = nodes[i].angle_z_q14 * 360.0f / 65536.0f;
                if (!angle_is_valid(angle_deg)) continue;

                int bin = angle_to_bin(angle_deg);
                if (bin < 0 || bin >= NUM_BINS) continue;

                bool is_moving = false;

                if (baseline_count[bin] == 0) {
                    is_moving = true;
                } else {
                    float baseline_distance = baseline_sum[bin] / (float)baseline_count[bin];
                    float difference = fabsf(dist_mm - baseline_distance);

                    if (difference > STATIC_TOLERANCE_MM) {
                        is_moving = true;
                    }
                }

                if (is_moving) {
		    float angle_rad = angle_deg * (float)M_PI / 180.0f;
		    
		    float raw_x = dist_mm * cosf(angle_rad);
		    float raw_y = dist_mm * sinf(angle_rad);

		    DynamicPoint p;
		    // Store directly rotated coordinates
		    p.x_mm = -raw_y;      
		    p.y_mm = raw_x;     
		    p.timestamp_ms = now;
		    
		    dynamic_points.push_back(p);
		}
            }

            // 4. DESSIN DES POINTS MOBILES (ROUGE)
            for (const DynamicPoint& p : dynamic_points) {
                uint32_t age = (uint32_t)(now - p.timestamp_ms);
                float life = 1.0f - ((float)age / (float)DYNAMIC_LIFETIME_MS);
                if (life < 0.0f) life = 0.0f;

                Uint8 red_val = (Uint8)(255.0f * life);
                SDL_SetRenderDrawColor(renderer, red_val, 0, 0, 255);

                SDL_Rect pt = { cx + (int)(p.x_mm * scale) - 2, cy + (int)(p.y_mm * scale) - 2, 4, 4 };
                SDL_RenderFillRect(renderer, &pt);

                moving_count++;
            }
        }

        // CENTRE LIDAR
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        SDL_Rect center = { cx - 3, cy - 3, 6, 6 };
        SDL_RenderFillRect(renderer, &center);

        SDL_RenderPresent(renderer);

        // TITRE
        char title[128];
        if (!calibrated) {
            snprintf(title, sizeof(title), "LIDAR - Calibration %d/%d", calibration_scan, CALIBRATION_SCANS);
        } else {
            snprintf(title, sizeof(title), "LIDAR - Objets mobiles : %d", moving_count);
        }
        SDL_SetWindowTitle(window, title);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    drv->stop();
    usleep(20 * 1000);
    drv->setMotorSpeed(0);
    delete drv;

    return 0;
}
