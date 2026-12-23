<<<<<<< HEAD
=======
/*
 * LIDAR viewer - RPLidar A1
 * Init du LIDAR (base : simple_grabber) + fenetre SDL2 qui affiche
 * les points autour du LIDAR (vue du dessus, LIDAR au centre).
 *
 * Touches : + / -  zoom      Echap : quitter
 */

>>>>>>> developLidar
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
<<<<<<< HEAD
=======
#include <unistd.h>

#include <SDL2/SDL.h>
>>>>>>> developLidar

#include "sl_lidar.h"
#include "sl_lidar_driver.h"

#ifndef _countof
#define _countof(_Array) (int)(sizeof(_Array) / sizeof(_Array[0]))
#endif

<<<<<<< HEAD
#include <unistd.h>
static inline void delay(sl_word_size_t ms) {
    while (ms >= 1000) {
        usleep(1000 * 1000);
        ms -= 1000;
    }
    if (ms != 0) usleep(ms * 1000);
}

using namespace sl;

static const char* SERIAL_PORT = "/dev/ttyUSB0";
static const sl_u32 BAUDRATE   = 115200;

int main() {
	IChannel* channel;
	ILidarDriver* drv = *createLidarDriver();

	if (!drv) {
		fprintf(stderr, "Erreur: mémoire insuffisante\n");
		return -1;
	}

	printf("Tentative de connexion sur %s...\n", SERIAL_PORT);
	fflush(stdout);

	auto channel_result = createSerialPortChannel(SERIAL_PORT, BAUDRATE);
	if (SL_IS_FAIL(channel_result)) {
	    fprintf(stderr, "Erreur: impossible de créer le canal série sur %s\n", SERIAL_PORT);
	    delete drv;
	    return -1;
	}
	channel = *channel_result;

	printf("Canal créé, connexion au driver...\n");
	fflush(stdout);

	if (SL_IS_FAIL(drv->connect(channel))) {
	    fprintf(stderr, "Erreur: impossible de se connecter à %s\n", SERIAL_PORT);
	    delete drv;
	    return -1;
	}

	printf("Connecté !\n");
	fflush(stdout);

    sl_lidar_response_device_info_t devinfo;
    if (SL_IS_OK(drv->getDeviceInfo(devinfo))) {
        printf("LIDAR connecté. Firmware: %d.%02d\n",
               devinfo.firmware_version >> 8,
               devinfo.firmware_version & 0xFF);
=======
using namespace sl;

// ---- PARAMETRES A ADAPTER ----
static const char*  SERIAL_PORT = "/dev/ttyUSB0";
static const sl_u32 BAUDRATE    = 115200;   // A1 = 115200

static const int   WIN_SIZE      = 800;     // fenetre carree en pixels
static float       range_mm      = 3000.0f; // portee affichee (rayon), modifiable avec +/-
static const float RING_STEP_MM  = 500.0f;  // un cercle tous les 500 mm

// Dessine un cercle avec des segments
static void draw_circle(SDL_Renderer* r, int cx, int cy, float radius_px)
{
    const int SEG = 90;
    for (int i = 0; i < SEG; ++i) {
        float a1 = 2.0f * (float)M_PI * i / SEG;
        float a2 = 2.0f * (float)M_PI * (i + 1) / SEG;
        SDL_RenderDrawLine(r,
            cx + (int)(radius_px * cosf(a1)), cy + (int)(radius_px * sinf(a1)),
            cx + (int)(radius_px * cosf(a2)), cy + (int)(radius_px * sinf(a2)));
    }
}

int main(int argc, char* argv[])
{
    (void)argc; (void)argv;

    // ---------- Connexion au LIDAR ----------
    ILidarDriver* drv = *createLidarDriver();
    if (!drv) {
        fprintf(stderr, "Erreur: memoire insuffisante\n");
        return -1;
    }

    printf("Tentative de connexion sur %s...\n", SERIAL_PORT);
    fflush(stdout);

    IChannel* channel = *createSerialPortChannel(SERIAL_PORT, BAUDRATE);
    if (!channel) {
        fprintf(stderr, "Erreur: impossible de creer le canal serie sur %s\n", SERIAL_PORT);
        delete drv;
        return -1;
    }

    if (SL_IS_FAIL(drv->connect(channel))) {
        fprintf(stderr, "Erreur: impossible de se connecter a %s\n", SERIAL_PORT);
        delete drv;
        return -1;
    }
    printf("Connecte !\n");
    fflush(stdout);

    sl_lidar_response_device_info_t devinfo;
    if (SL_IS_OK(drv->getDeviceInfo(devinfo))) {
        printf("Firmware: %d.%02d\n", devinfo.firmware_version >> 8, devinfo.firmware_version & 0xFF);
>>>>>>> developLidar
    }

    sl_lidar_response_device_health_t healthinfo;
    if (SL_IS_OK(drv->getHealth(healthinfo))) {
        if (healthinfo.status == SL_LIDAR_STATUS_ERROR) {
<<<<<<< HEAD
            fprintf(stderr, "Erreur: LIDAR en état d'erreur, reboot nécessaire\n");
=======
            fprintf(stderr, "Erreur: LIDAR en etat d'erreur, reboot necessaire\n");
>>>>>>> developLidar
            delete drv;
            return -1;
        }
    }

    drv->setMotorSpeed();
    if (SL_IS_FAIL(drv->startScan(0, 1))) {
<<<<<<< HEAD
        fprintf(stderr, "Erreur: impossible de démarrer le scan\n");
=======
        fprintf(stderr, "Erreur: impossible de demarrer le scan\n");
        delete drv;
        return -1;
    }
    usleep(1000 * 1000); // laisse le moteur monter en vitesse

    // ---------- Fenetre SDL2 ----------
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "Erreur SDL_Init: %s\n", SDL_GetError());
        drv->stop();
        drv->setMotorSpeed(0);
>>>>>>> developLidar
        delete drv;
        return -1;
    }

<<<<<<< HEAD
    delay(1000);

    printf("Scan en cours (Ctrl+C pour arrêter)...\n");

    while (true) {
=======
    SDL_Window* window = SDL_CreateWindow("LIDAR", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                                          WIN_SIZE, WIN_SIZE, 0);
    SDL_Renderer* renderer = window ? SDL_CreateRenderer(window, -1, 0) : NULL;
    if (!window || !renderer) {
        fprintf(stderr, "Erreur creation fenetre: %s\n", SDL_GetError());
        SDL_Quit();
        drv->stop();
        drv->setMotorSpeed(0);
        delete drv;
        return -1;
    }

    const int cx = WIN_SIZE / 2;
    const int cy = WIN_SIZE / 2;

    printf("Fenetre ouverte (+/- : zoom, Echap : quitter)\n");

    // ---------- Boucle principale : 1 tour de LIDAR = 1 image ----------
    bool running = true;
    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = false;
            if (e.type == SDL_KEYDOWN) {
                SDL_Keycode k = e.key.keysym.sym;
                if (k == SDLK_ESCAPE) running = false;
                if (k == SDLK_PLUS || k == SDLK_KP_PLUS || k == SDLK_EQUALS) range_mm *= 0.8f;
                if (k == SDLK_MINUS || k == SDLK_KP_MINUS)                   range_mm *= 1.25f;
                if (range_mm < 300.0f)   range_mm = 300.0f;
                if (range_mm > 12000.0f) range_mm = 12000.0f;
            }
        }

>>>>>>> developLidar
        sl_lidar_response_measurement_node_hq_t nodes[8192];
        size_t count = _countof(nodes);

        sl_result ans = drv->grabScanDataHq(nodes, count, 0);
<<<<<<< HEAD
        if (SL_IS_OK(ans)) {
            drv->ascendScanData(nodes, count);

            for (size_t i = 0; i < count; ++i) {
                float angle_deg = (nodes[i].angle_z_q14 * 90.f) / 16384.f;
                float dist_mm   = nodes[i].dist_mm_q2 / 4.0f;
                float quality   = nodes[i].quality;

                if (dist_mm <= 0.0f) continue;

                float angle_rad = angle_deg * (float)M_PI / 180.0f;
                float x = dist_mm * cosf(angle_rad);
                float y = dist_mm * sinf(angle_rad);

                printf("angle=%.2f dist=%.1fmm x=%.1f y=%.1f q=%.0f\n",
                       angle_deg, dist_mm, x, y, quality);
            }
        } else if (ans != SL_RESULT_OPERATION_TIMEOUT) {
            fprintf(stderr, "Erreur scan: %x\n", ans);
        }
    }

    drv->stop();
    delay(20);
=======
        if (SL_IS_FAIL(ans)) {
            if (ans != SL_RESULT_OPERATION_TIMEOUT) fprintf(stderr, "Erreur scan: %x\n", ans);
            continue;
        }
        drv->ascendScanData(nodes, count);

        float scale = (WIN_SIZE / 2 - 10) / range_mm; // pixels par mm

        // Fond
        SDL_SetRenderDrawColor(renderer, 15, 15, 20, 255);
        SDL_RenderClear(renderer);

        // Cercles de distance + axes
        SDL_SetRenderDrawColor(renderer, 60, 60, 70, 255);
        for (float r = RING_STEP_MM; r <= range_mm; r += RING_STEP_MM)
            draw_circle(renderer, cx, cy, r * scale);
        SDL_RenderDrawLine(renderer, 0, cy, WIN_SIZE, cy);
        SDL_RenderDrawLine(renderer, cx, 0, cx, WIN_SIZE);

        // Points du scan
        int valid = 0;
        SDL_SetRenderDrawColor(renderer, 0, 255, 100, 255);
        for (size_t i = 0; i < count; ++i) {
            float dist_mm = nodes[i].dist_mm_q2 / 4.0f;
            if (dist_mm <= 0.0f || dist_mm > range_mm) continue;

            float angle_rad = (nodes[i].angle_z_q14 * 90.f / 16384.f) * (float)M_PI / 180.0f;
            float x = dist_mm * cosf(angle_rad);
            float y = dist_mm * sinf(angle_rad);

            // Ecran : y vers le bas => les angles croissent dans le sens horaire
            SDL_Rect pt = { cx + (int)(x * scale) - 1, cy + (int)(y * scale) - 1, 3, 3 };
            SDL_RenderFillRect(renderer, &pt);
            ++valid;
        }

        // LIDAR au centre
        SDL_SetRenderDrawColor(renderer, 255, 60, 60, 255);
        SDL_Rect center = { cx - 3, cy - 3, 6, 6 };
        SDL_RenderFillRect(renderer, &center);

        SDL_RenderPresent(renderer);

        char title[128];
        snprintf(title, sizeof(title), "LIDAR - portee %.0f mm - %d points (+/- zoom)", range_mm, valid);
        SDL_SetWindowTitle(window, title);
    }

    // ---------- Nettoyage ----------
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    drv->stop();
    usleep(20 * 1000);
>>>>>>> developLidar
    drv->setMotorSpeed(0);
    delete drv;
    return 0;
}
