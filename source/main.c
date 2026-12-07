// padstream 3D: standalone Switch homebrew. Shows your controller's motion and vibration as a live 3D
// simulation on the Switch screen (software renderer, no PC needed).
// DPAD orbit | ZL/ZR zoom | Y calibrate (lay flat, screen up) | X swap left/right | B reset yaw
// A shake (simulation) | L toggle simulation/live | + quit
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <switch.h>
#include "core3d.h"

enum { H_FULL, H_DUAL_L, H_DUAL_R, H_LEFT, H_RIGHT, H_HANDHELD, H_COUNT };
#define CAL_FILE "sdmc:/config/padstream/cal.bin"

static App app;

static void cal_save(void) {
    mkdir("sdmc:/config", 0777); mkdir("sdmc:/config/padstream", 0777);
    FILE *f = fopen(CAL_FILE, "wb");
    if (f) { fwrite(&app.cal, sizeof app.cal, 1, f); fwrite(&app.flip, sizeof app.flip, 1, f); fclose(f); }
}
static void cal_load(void) {
    FILE *f = fopen(CAL_FILE, "rb");
    if (!f) return;
    M3 m; int flip;
    if (fread(&m, sizeof m, 1, f) == 1 && fread(&flip, sizeof flip, 1, f) == 1) { app.cal = m; app.flip = flip; }
    fclose(f);
}

int main(void) {
    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad; padInitializeDefault(&pad);

    HidSixAxisSensorHandle h[H_COUNT]; bool started[H_COUNT] = {0};
    hidGetSixAxisSensorHandles(&h[H_FULL], 1, HidNpadIdType_No1, HidNpadStyleTag_NpadFullKey);
    hidGetSixAxisSensorHandles(&h[H_DUAL_L], 2, HidNpadIdType_No1, HidNpadStyleTag_NpadJoyDual);
    hidGetSixAxisSensorHandles(&h[H_LEFT], 1, HidNpadIdType_No1, HidNpadStyleTag_NpadJoyLeft);
    hidGetSixAxisSensorHandles(&h[H_RIGHT], 1, HidNpadIdType_No1, HidNpadStyleTag_NpadJoyRight);
    hidGetSixAxisSensorHandles(&h[H_HANDHELD], 1, HidNpadIdType_Handheld, HidNpadStyleTag_NpadHandheld);
    for (int i = 0; i < H_COUNT; i++) if (R_SUCCEEDED(hidStartSixAxisSensor(h[i]))) started[i] = true;

    NWindow *win = nwindowGetDefault();
    Framebuffer fb;
    framebufferCreate(&fb, win, SW, SH, PIXEL_FORMAT_RGBA_8888, 2);
    framebufferMakeLinear(&fb);

    app_init(&app); cal_load();
    bool live = true; int sel = -1; uint64_t last_sn = 0; double since_data = 0;
    const float dt = 1.0f / 60.0f;
    char status[64] = "";

    while (appletMainLoop()) {
        padUpdate(&pad);
        u64 down = padGetButtonsDown(&pad), held = padGetButtons(&pad);
        if (down & HidNpadButton_Plus) break;
        if (down & HidNpadButton_L) { live = !live; app_reset_pose(&app); app.pos = app.vel = v3(0, 0, 0); since_data = 0; }
        if (down & HidNpadButton_B) app_reset_pose(&app);
        if (down & HidNpadButton_X) { app.flip = !app.flip; app_reset_pose(&app); cal_save(); }
        if (down & HidNpadButton_A) app.shake = 1.6f;
        if (down & HidNpadButton_Y) {
            if (live && app.hasraw) {
                float n = vlen(app.rawlp);
                app.cal = rot_to_up(vmul(app.rawlp, 1 / n)); app_reset_pose(&app); cal_save();
                snprintf(status, sizeof status, "CALIBRATED: THIS POSE IS NOW LEVEL");
            } else snprintf(status, sizeof status, "CALIBRATION NEEDS LIVE MOTION DATA");
            since_data = -3;   // keep the message up for a few seconds
        }
        if (held & HidNpadButton_Left) app.yaw -= 0.03f;
        if (held & HidNpadButton_Right) app.yaw += 0.03f;
        if (held & HidNpadButton_Up) app.pitch = fminf(1.4f, app.pitch + 0.02f);
        if (held & HidNpadButton_Down) app.pitch = fmaxf(-1.4f, app.pitch - 0.02f);
        if (held & HidNpadButton_ZL) app.dist = fminf(22, app.dist * 1.02f);
        if (held & HidNpadButton_ZR) app.dist = fmaxf(4, app.dist / 1.02f);

        if (live) {
            u32 style = padGetStyleSet(&pad);
            int want = (style & HidNpadStyleTag_NpadHandheld) ? H_HANDHELD : (style & HidNpadStyleTag_NpadJoyDual) ? H_DUAL_L :
                       (style & HidNpadStyleTag_NpadFullKey) ? H_FULL : (style & HidNpadStyleTag_NpadJoyLeft) ? H_LEFT :
                       (style & HidNpadStyleTag_NpadJoyRight) ? H_RIGHT : -1;
            if (want != sel) { sel = want; last_sn = 0; app.hasraw = 0; }
            HidSixAxisSensorState st[8]; int n = 0;
            if (sel >= 0 && started[sel]) n = (int)hidGetSixAxisSensorStates(h[sel], st, 8);
            for (int i = n - 1; i >= 0; i--) {                 // oldest -> newest, keeps high-frequency vibration
                if (st[i].sampling_number <= last_sn) continue;
                V3 acc = v3(st[i].acceleration.x, st[i].acceleration.y, st[i].acceleration.z);
                V3 gyr = v3(st[i].angular_velocity.x, st[i].angular_velocity.y, st[i].angular_velocity.z);
                app.rawlp = app.hasraw ? vadd(app.rawlp, vmul(vsub(acc, app.rawlp), 0.1f)) : acc; app.hasraw = 1;
                float sdt = st[i].delta_time ? (float)st[i].delta_time * 1e-9f : 0.005f;
                fuse(&app, sensor_map(&app, acc), sensor_map(&app, gyr), sdt);
                last_sn = st[i].sampling_number;
                since_data = 0;
            }
            HidAnalogStickState l = padGetStickPos(&pad, 0), r = padGetStickPos(&pad, 1);
            app.lx = l.x / 32767.0f; app.ly = l.y / 32767.0f; app.rx = r.x / 32767.0f; app.ry = r.y / 32767.0f;
            app.btn = held;
            if (n == 0) since_data += dt;
            if (since_data > 2.0f) snprintf(status, sizeof status, "NO MOTION DATA - PRESS L FOR SIMULATION");
            else if (since_data >= 0 && since_data < 2.0f && n > 0) status[0] = 0;
        } else {
            sim_step(&app, dt);
            status[0] = 0;
        }
        if (since_data < 0) since_data += dt;
        app_frame(&app, dt);

        u32 stride; uint32_t *px = (uint32_t *)framebufferBegin(&fb, &stride);
        scene_render(&app, px, (int)(stride / 4), live, status);
        framebufferEnd(&fb);
    }

    for (int i = 0; i < H_COUNT; i++) if (started[i]) hidStopSixAxisSensor(h[i]);
    framebufferClose(&fb);
    return 0;
}
