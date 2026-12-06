// padstream: streams all controller data (buttons, sticks, accel, gyro, angle)
// to a PC as JSON over UDP. The PC app connects to the Switch (sends a hello
// packet to port 9000); the Switch then streams back to whoever said hello.
// No config file needed. Press + to quit.
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <switch.h>

#define PORT          9000
#define NUM_PADS      4
#define HELLO         "PADSTREAM-HELLO"
#define HELLO_TIMEOUT 5000000000ULL  // stop streaming 5 s after the last hello (ns)

enum { H_FULL, H_DUAL_L, H_DUAL_R, H_LEFT, H_RIGHT, H_HANDHELD, H_COUNT };

typedef struct {
    PadState pad;
    HidSixAxisSensorHandle h[H_COUNT];
    bool started[H_COUNT];
} Slot;

static Slot slots[NUM_PADS];
static const HidNpadIdType IDS[NUM_PADS] = {
    HidNpadIdType_No1, HidNpadIdType_No2, HidNpadIdType_No3, HidNpadIdType_No4
};

static void sensor_start(Slot *s, int idx) {
    if (R_SUCCEEDED(hidStartSixAxisSensor(s->h[idx]))) s->started[idx] = true;
}

static void init_slot(Slot *s, HidNpadIdType id) {
    padInitialize(&s->pad, id);
    hidGetSixAxisSensorHandles(&s->h[H_FULL],   1, id, HidNpadStyleTag_NpadFullKey);
    hidGetSixAxisSensorHandles(&s->h[H_DUAL_L], 2, id, HidNpadStyleTag_NpadJoyDual); // fills H_DUAL_L + H_DUAL_R
    hidGetSixAxisSensorHandles(&s->h[H_LEFT],   1, id, HidNpadStyleTag_NpadJoyLeft);
    hidGetSixAxisSensorHandles(&s->h[H_RIGHT],  1, id, HidNpadStyleTag_NpadJoyRight);
    for (int i = H_FULL; i <= H_RIGHT; i++) sensor_start(s, i);
    if (id == HidNpadIdType_No1) { // handheld mode is reported through player 1
        hidGetSixAxisSensorHandles(&s->h[H_HANDHELD], 1, HidNpadIdType_Handheld, HidNpadStyleTag_NpadHandheld);
        sensor_start(s, H_HANDHELD);
    }
}

// Appends one IMU sample as a JSON object. Returns chars written (0 if no data).
static int append_imu(char *buf, size_t cap, int sensor_id, HidSixAxisSensorHandle h, bool comma) {
    HidSixAxisSensorState st;
    if (hidGetSixAxisSensorStates(h, &st, 1) < 1) return 0;
    return snprintf(buf, cap,
        "%s{\"s\":%d,\"n\":%llu,\"dt\":%llu,"
        "\"acc\":[%.4f,%.4f,%.4f],\"gyr\":[%.4f,%.4f,%.4f],\"ang\":[%.4f,%.4f,%.4f]}",
        comma ? "," : "", sensor_id,
        (unsigned long long)st.sampling_number, (unsigned long long)st.delta_time,
        st.acceleration.x, st.acceleration.y, st.acceleration.z,
        st.angular_velocity.x, st.angular_velocity.y, st.angular_velocity.z,
        st.angle.x, st.angle.y, st.angle.z);
}

static void get_own_ip(char *out, size_t cap) {
    struct in_addr a;
    a.s_addr = gethostid();
    snprintf(out, cap, "%s", inet_ntoa(a));
}

int main(void) {
    consoleInit(NULL);
    padConfigureInput(NUM_PADS, HidNpadStyleSet_NpadStandard);

    socketInitializeDefault();
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in me = {0};
    me.sin_family = AF_INET;
    me.sin_port = htons(PORT);
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    bind(sock, (struct sockaddr *)&me, sizeof(me));
    fcntl(sock, F_SETFL, fcntl(sock, F_GETFL, 0) | O_NONBLOCK);

    for (int i = 0; i < NUM_PADS; i++) init_slot(&slots[i], IDS[i]);

    struct sockaddr_in dst = {0};
    bool have_dst = false;
    u64 last_hello = 0;
    unsigned long long sent = 0;
    unsigned frame = 0;
    char my_ip[32];
    get_own_ip(my_ip, sizeof(my_ip));
    char buf[1400];
    bool quit = false;

    while (appletMainLoop() && !quit) {
        u64 now = armTicksToNs(armGetSystemTick());

        // Listen for hello packets from the PC app.
        for (;;) {
            char rbuf[64];
            struct sockaddr_in from;
            socklen_t fl = sizeof(from);
            ssize_t r = recvfrom(sock, rbuf, sizeof(rbuf) - 1, 0, (struct sockaddr *)&from, &fl);
            if (r <= 0) break;
            rbuf[r] = 0;
            if (strncmp(rbuf, HELLO, strlen(HELLO)) == 0) {
                dst = from; have_dst = true; last_hello = now;
            }
        }
        bool streaming = have_dst && (now - last_hello) < HELLO_TIMEOUT;

        for (int i = 0; i < NUM_PADS; i++) {
            Slot *s = &slots[i];
            padUpdate(&s->pad);
            if (padGetButtonsDown(&s->pad) & HidNpadButton_Plus) quit = true;
            if (!streaming) continue;

            u32 style = padGetStyleSet(&s->pad);
            if (!style || !padIsConnected(&s->pad)) continue;

            int sensors[2] = {-1, -1};
            if      ((style & HidNpadStyleTag_NpadHandheld) && i == 0) sensors[0] = H_HANDHELD;
            else if (style & HidNpadStyleTag_NpadJoyDual)  { sensors[0] = H_DUAL_L; sensors[1] = H_DUAL_R; }
            else if (style & HidNpadStyleTag_NpadFullKey)   sensors[0] = H_FULL;
            else if (style & HidNpadStyleTag_NpadJoyLeft)   sensors[0] = H_LEFT;
            else if (style & HidNpadStyleTag_NpadJoyRight)  sensors[0] = H_RIGHT;

            HidAnalogStickState l = padGetStickPos(&s->pad, 0);
            HidAnalogStickState r = padGetStickPos(&s->pad, 1);

            int n = snprintf(buf, sizeof(buf),
                "{\"t\":%llu,\"pad\":%d,\"style\":%u,\"buttons\":%llu,"
                "\"lx\":%d,\"ly\":%d,\"rx\":%d,\"ry\":%d,\"imu\":[",
                (unsigned long long)(now / 1000000ULL),
                i, (unsigned)style, (unsigned long long)padGetButtons(&s->pad),
                (int)l.x, (int)l.y, (int)r.x, (int)r.y);

            bool first = true;
            for (int k = 0; k < 2; k++) {
                if (sensors[k] < 0) continue;
                int w = append_imu(buf + n, sizeof(buf) - n, sensors[k], s->h[sensors[k]], !first);
                if (w > 0) { n += w; first = false; }
            }
            n += snprintf(buf + n, sizeof(buf) - n, "]}");

            sendto(sock, buf, n, 0, (struct sockaddr *)&dst, sizeof(dst));
            sent++;
        }

        if ((frame++ % 300) == 0) get_own_ip(my_ip, sizeof(my_ip));
        printf("\x1b[1;1HpadStream\x1b[K\n\n");
        printf("Switch IP: %s   (enter this in the PC app)\x1b[K\n", my_ip);
        printf("UDP port:  %d\x1b[K\n\n", PORT);
        if (streaming) printf("Status: streaming to %s   (%llu packets)\x1b[K\n", inet_ntoa(dst.sin_addr), sent);
        else           printf("Status: waiting for the PC app to connect...\x1b[K\n");
        printf("\nPress + to quit.\x1b[K\n");
        consoleUpdate(NULL);
    }

    for (int i = 0; i < NUM_PADS; i++)
        for (int k = 0; k < H_COUNT; k++)
            if (slots[i].started[k]) hidStopSixAxisSensor(slots[i].h[k]);

    close(sock);
    socketExit();
    consoleExit(NULL);
    return 0;
}
