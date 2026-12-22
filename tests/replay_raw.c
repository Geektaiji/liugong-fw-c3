/* 用真实录制 CSV 回放验证台阶计数（板端同款 stair.c）：
 *   raw csv 列：seq,t_ms,pressure_pa,vert_g,mag_g,yaw_deg,mark,stairs8
 * 编译：gcc -std=c11 -O2 -I../main replay_raw.c ../main/stair.c -lm -o replay_raw
 * 用法：./replay_raw raw_xxx.csv [dP_centiPa N]   （默认 4376 24，即 43.76 Pa / 24 级） */
#include "stair.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s raw.csv [dp_cpa N]\n", argv[0]); return 2; }
    int dp = argc >= 4 ? atoi(argv[2]) : 4376;
    int nf = argc >= 4 ? atoi(argv[3]) : 24;

    FILE *f = fopen(argv[1], "r");
    if (!f) { perror(argv[1]); return 2; }
    char line[512];
    if (!fgets(line, sizeof(line), f)) return 2;   /* header */

    stair_t s;
    stair_reset(&s);
    stair_set_param(15, (uint16_t)dp);
    stair_set_param(16, (uint16_t)nf);
    stair_set_param(1, 10);
    stair_set_param(2, 35);
    stair_set_param(3, 6000);
    if (argc >= 7) { stair_set_param(6, atoi(argv[4])); stair_set_param(7, atoi(argv[5])); stair_set_param(8, atoi(argv[6])); }

    long base = -1;
    while (fgets(line, sizeof(line), f)) {
        char *tok = strtok(line, ",\n");
        if (!tok) continue;
        char *col[8];
        int nc = 0;
        col[nc++] = tok;
        while (nc < 8 && (tok = strtok(NULL, ",\n"))) col[nc++] = tok;
        if (nc < 4) continue;
        long t_ms = strtol(col[1], NULL, 10);
        double pa = strtod(col[2], NULL);
        double vert = strtod(col[3], NULL);
        if (base < 0) base = t_ms;
        uint32_t t = (uint32_t)(t_ms - base);
        stair_feed_pressure(&s, t, (float)pa);
        stair_feed_vertical(&s, t, (float)vert);
    }
    fclose(f);
    printf("%s: stairs=%u climb=%.2f m steps=%lu\n", argv[1], (unsigned)s.stairs, (double)s.climb_m, (unsigned long)s.steps);
    return 0;
}
