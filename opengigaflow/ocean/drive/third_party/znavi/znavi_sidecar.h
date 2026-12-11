// .znavi sidecar: precomputed navigation tables of a map binary, byte-compatible with PufferDrive's ZNAV v2.
//
// A sidecar caches the (batch) navigation of a map so simulators do not rebuild it at every load. It is bound to
// the map file by its CRC-32 and size only. Little-endian layout:
//   char magic[4] "ZNAV", int32 version (2), uint32 map crc32, uint64 map size,
//   int32 num_roads (= map polylines), num_objects, num_lines, num_goals, samples_per_goal,
//   int32 line_road[num_lines] (polyline), line_segment[num_lines], line_num_sub[num_lines],
//   int32 object_goal[num_objects] (goal index or -1),
//   int32 next_entity[G*S], next_point[G*S], float32 feasibility_left/center/right[G*S], distance_to_goal[G*S]
// Tables are indexed [goal * S + line_sample_offset[line] + point]; entity = goal * num_lines + line.

#ifndef ZNAVI_SIDECAR_H
#define ZNAVI_SIDECAR_H

#include "znavi_runtime.h"

#if defined(__unix__) || defined(__APPLE__)
#include <unistd.h>
#define ZNAVI_PID() ((long)getpid())
#else
#define ZNAVI_PID() 0L
#endif

#define ZNAVI_SIDECAR_SUFFIX ".znavi"
#define ZNAVI_SIDECAR_VERSION 2 // bump whenever znavi_build output changes

// zlib-compatible CRC-32 and byte size of a file. Returns 0 on success.
static inline int znavi_file_crc32(const char *path, uint32_t *crc_out, uint64_t *size_out) {
    uint32_t table[256];
    for (uint32_t b = 0; b < 256; b++) {
        uint32_t c = b;
        for (int k = 0; k < 8; k++)
            c = (c & 1u) ? (c >> 1) ^ 0xEDB88320u : c >> 1;
        table[b] = c;
    }
    FILE *file = fopen(path, "rb");
    if (file == NULL)
        return -1;
    unsigned char chunk[1 << 14];
    uint32_t crc = 0xFFFFFFFFu;
    uint64_t size = 0;
    size_t n;
    while ((n = fread(chunk, 1, sizeof(chunk), file)) > 0) {
        for (size_t i = 0; i < n; i++)
            crc = table[(crc ^ chunk[i]) & 0xFFu] ^ (crc >> 8);
        size += n;
    }
    int error = ferror(file);
    fclose(file);
    if (error)
        return -1;
    *crc_out = crc ^ 0xFFFFFFFFu;
    *size_out = size;
    return 0;
}

// "<map without .bin>.znavi"; caller frees.
static inline char *znavi_sidecar_path(const char *map_path) {
    size_t n = strlen(map_path);
    size_t stem = n >= 4 && strcmp(map_path + n - 4, ".bin") == 0 ? n - 4 : n;
    size_t length = stem + strlen(ZNAVI_SIDECAR_SUFFIX) + 1;
    char *path = (char *)znb_alloc(length, 1);
    memcpy(path, map_path, stem);
    memcpy(path + stem, ZNAVI_SIDECAR_SUFFIX, strlen(ZNAVI_SIDECAR_SUFFIX) + 1);
    return path;
}

static inline int znavi_write_all(FILE *f, const void *data, size_t size, size_t count) {
    return count == 0 || fwrite(data, size, count, f) == count;
}

// Writes the tables of `zn` atomically (temporary file + rename). `object_goal` [num_objects] is the goal index of
// each scenario object (or -1), e.g. the agent_goal of znavi_create_batch. Returns 0 on success.
static inline int znavi_sidecar_write(const char *path, uint32_t map_crc, uint64_t map_size, const ZNavi *zn,
                                      int num_objects, const int *object_goal) {
    size_t tmp_length = strlen(path) + 32;
    char *tmp = (char *)znb_alloc(tmp_length, 1);
    snprintf(tmp, tmp_length, "%s.tmp.%ld", path, ZNAVI_PID());
    FILE *f = fopen(tmp, "wb");
    if (f == NULL) {
        free(tmp);
        return -1;
    }
    int nl = zn->num_lines, ng = zn->num_goals;
    size_t gs = (size_t)ng * zn->samples_per_goal;
    int *num_sub = (int *)znb_alloc((size_t)nl, sizeof(int));
    int *goals = (int *)znb_alloc((size_t)num_objects, sizeof(int));
    for (int l = 0; l < nl; l++)
        num_sub[l] = zn->line_num_points[l] - 1;
    for (int i = 0; i < num_objects; i++)
        goals[i] = object_goal != NULL ? object_goal[i] : -1;
    int32_t version = ZNAVI_SIDECAR_VERSION;
    int32_t counts[5] = {zn->num_polylines, num_objects, nl, ng, zn->samples_per_goal};
    int ok = fwrite("ZNAV", 1, 4, f) == 4 && znavi_write_all(f, &version, sizeof(version), 1) &&
             znavi_write_all(f, &map_crc, sizeof(map_crc), 1) && znavi_write_all(f, &map_size, sizeof(map_size), 1) &&
             znavi_write_all(f, counts, sizeof(int32_t), 5) &&
             znavi_write_all(f, zn->line_polyline, sizeof(int), (size_t)nl) &&
             znavi_write_all(f, zn->line_segment, sizeof(int), (size_t)nl) &&
             znavi_write_all(f, num_sub, sizeof(int), (size_t)nl) &&
             znavi_write_all(f, goals, sizeof(int), (size_t)num_objects) &&
             znavi_write_all(f, zn->next_entity, sizeof(int), gs) &&
             znavi_write_all(f, zn->next_point, sizeof(int), gs) &&
             znavi_write_all(f, zn->feasibility_left, sizeof(float), gs) &&
             znavi_write_all(f, zn->feasibility_center, sizeof(float), gs) &&
             znavi_write_all(f, zn->feasibility_right, sizeof(float), gs) &&
             znavi_write_all(f, zn->distance_to_goal, sizeof(float), gs);
    ok = (fclose(f) == 0) && ok;
    ok = ok && rename(tmp, path) == 0;
    if (!ok)
        remove(tmp);
    free(goals);
    free(num_sub);
    free(tmp);
    return ok ? 0 : -1;
}

static inline int znavi_read_ints(FILE *f, int *dst, size_t n) { return n == 0 || fread(dst, sizeof(int), n, f) == n; }
static inline int znavi_read_floats(FILE *f, float *dst, size_t n) {
    return n == 0 || fread(dst, sizeof(float), n, f) == n;
}

// Reads a sidecar for the map `in` (the same polylines, in the same order, as when it was written) and validates
// it against the map fingerprint (map_crc / map_size, see znavi_file_crc32) and num_objects (-1: any). Writes the
// object goals to object_goal_out [num_objects] when not NULL. Returns NULL and sets *error on any mismatch.
// Goal positions of loaded tables are the centre of the goal's first zero-distance sample. The result has no
// routing graph; call znavi_enable_online to add goals online.
static inline ZNavi *znavi_sidecar_read(const char *path, const ZNaviMapInput *in, const ZNaviBuildConfig *bcfg,
                                        const ZNaviRuntimeConfig *rcfg, uint32_t map_crc, uint64_t map_size,
                                        int num_objects, int *object_goal_out, const char **error) {
    *error = NULL;
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        *error = "cannot open";
        return NULL;
    }
    char magic[4];
    int32_t version, counts[5];
    uint32_t file_crc;
    uint64_t file_size;
    if (fread(magic, 1, 4, f) != 4 || memcmp(magic, "ZNAV", 4) != 0 || fread(&version, sizeof(version), 1, f) != 1)
        *error = "not a .znavi file";
    else if (version != ZNAVI_SIDECAR_VERSION)
        *error = "written by another navigation builder version";
    else if (fread(&file_crc, sizeof(file_crc), 1, f) != 1 || fread(&file_size, sizeof(file_size), 1, f) != 1 ||
             fread(counts, sizeof(int32_t), 5, f) != 5)
        *error = "truncated header";
    else if (file_crc != map_crc || file_size != map_size)
        *error = "map fingerprint mismatch (the map binary changed)";
    if (*error != NULL) {
        fclose(f);
        return NULL;
    }
    int num_roads = counts[0], no = counts[1], nl = counts[2], ng = counts[3], S = counts[4];
    if (num_roads != in->num_polylines || (num_objects >= 0 && no != num_objects) || no < 0 || nl < 0 || ng < 0 ||
        S < 0 || (nl > 0 && ng > 1000000 / nl)) {
        *error = "invalid counts";
        fclose(f);
        return NULL;
    }
    ZNaviRuntimeConfig r = rcfg != NULL ? *rcfg : znavi_default_runtime_config();
    r.max_goals = ZNAVI_MAX(r.max_goals, ng);
    ZNavi *zn = znavi_alloc_map(in, bcfg, &r);
    int *lines = (int *)znb_alloc((size_t)3 * nl, sizeof(int));
    int *goals = (int *)znb_alloc((size_t)no, sizeof(int));
    if (zn == NULL)
        *error = "invalid map input";
    else if (!znavi_read_ints(f, lines, (size_t)3 * nl) || !znavi_read_ints(f, goals, (size_t)no))
        *error = "truncated body";
    else if (znavi_set_lines(zn, nl, lines, lines + nl, lines + 2 * nl) != 0)
        *error = "invalid line";
    else if (zn->samples_per_goal != S)
        *error = "samples_per_goal does not match the lines";
    for (int i = 0; *error == NULL && i < no; i++)
        if (goals[i] < -1 || goals[i] >= ng)
            *error = "invalid object goal";
    if (*error == NULL && znavi_reserve_goals(zn, ng) != 0)
        *error = "more goals than rcfg.max_goals";
    if (*error == NULL) {
        zn->num_goals = ng;
        for (int g = 0; g < ng; g++)
            zn->goal_refs[g] = 1; // pinned, like znavi_create_from_tables
        size_t gs = (size_t)ng * S;
        if (!znavi_read_ints(f, zn->next_entity, gs) || !znavi_read_ints(f, zn->next_point, gs) ||
            !znavi_read_floats(f, zn->feasibility_left, gs) || !znavi_read_floats(f, zn->feasibility_center, gs) ||
            !znavi_read_floats(f, zn->feasibility_right, gs) || !znavi_read_floats(f, zn->distance_to_goal, gs))
            *error = "truncated tables";
        else if (fgetc(f) != EOF)
            *error = "trailing bytes";
        for (size_t i = 0; *error == NULL && i < gs; i++) {
            int next = zn->next_entity[i];
            if (next == -1 && zn->next_point[i] == -1)
                continue;
            if (next < 0 || next >= ng * nl || zn->next_point[i] < 0 ||
                zn->next_point[i] >= zn->line_num_points[next % nl] - 1)
                *error = "invalid next hop";
        }
    }
    fclose(f);
    if (*error != NULL) {
        znavi_free(zn);
        free(lines);
        free(goals);
        return NULL;
    }
    for (int g = 0; g < ng; g++) {
        zn->goal_x[g] = zn->goal_y[g] = NAN;
        for (int l = 0; l < nl && isnan(zn->goal_x[g]); l++)
            for (int k = 0; k + 1 < zn->line_num_points[l]; k++)
                if (zn->distance_to_goal[(size_t)g * S + zn->line_sample_offset[l] + k] == 0.0f) {
                    float xa, ya, xb, yb;
                    znavi_point(zn, g * nl + l, k, &xa, &ya);
                    znavi_point(zn, g * nl + l, k + 1, &xb, &yb);
                    zn->goal_x[g] = 0.5f * (xa + xb);
                    zn->goal_y[g] = 0.5f * (ya + yb);
                    break;
                }
    }
    if (object_goal_out != NULL)
        memcpy(object_goal_out, goals, (size_t)no * sizeof(int));
    free(lines);
    free(goals);
    znavi_build_grid(zn);
    return zn;
}

#endif // ZNAVI_SIDECAR_H
