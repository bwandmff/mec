/*
 * @file fusion.c
 * @brief Enhanced Kalman Filter and Data Fusion
 * @description: 
 *   - 2D/3D Kalman filter for object tracking
 *   - Track lifecycle management with array storage
 *   - Sensor fusion support
 *   - Adaptive noise tuning
 */

#include "processor.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

/*============================================================================
 * Configuration
 *============================================================================*/

#define MAX_TRACKS           256     /* Maximum number of tracks */
#define TRACK_HASH_SIZE       64     /* Hash table size (power of 2) */
#define TRACK_GATE_DISTANCE   5.0f   /* Matching gate threshold (meters) */
#define TRACK_MAX_AGE        100     /* Max frames before track removal */

/*============================================================================
 * Matrix Operations (with SIMD hints for compiler vectorization)
 *============================================================================*/

static inline void mat4_copy(float dst[4][4], const float src[4][4]) {
    memcpy(dst, src, sizeof(float) * 16);
}

static inline void mat4_identity(float m[4][4]) {
    memset(m, 0, sizeof(float) * 16);
    m[0][0] = m[1][1] = m[2][2] = m[3][3] = 1.0f;
}

static inline void mat4_add(float result[4][4], const float a[4][4], const float b[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result[i][j] = a[i][j] + b[i][j];
        }
    }
}

static inline void mat4_sub(float result[4][4], const float a[4][4], const float b[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result[i][j] = a[i][j] - b[i][j];
        }
    }
}

static inline void mat4_transpose(float result[4][4], const float m[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            result[i][j] = m[j][i];
        }
    }
}

/* Unused helper functions for potential SIMD optimization */
__attribute__((unused))
static void mat4_mul(float C[4][4], const float A[4][4], const float B[4][4]) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            C[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + 
                      A[i][2] * B[2][j] + A[i][3] * B[3][j];
        }
    }
}

/*============================================================================
 * Track Management - Array-based with Hash Lookup
 *============================================================================*/

typedef enum {
    TRACK_INVALID = 0,
    TRACK_NEW,
    TRACK_TENTATIVE,
    TRACK_CONFIRMED,
    TRACK_LOST
} track_state_t;

typedef struct kalman_track {
    uint16_t        track_id;
    uint8_t         sensor_id;
    track_state_t   state;
    uint32_t        age;
    uint32_t        miss_count;
    uint32_t        hit_count;
    float           last_timestamp;
    float           process_noise;
    float           measure_noise;
    float           state_vec[4];
    float           covariance[4][4];
} kalman_track_t;

/* Track storage - array + hash for O(1) lookup */
typedef struct {
    kalman_track_t  tracks[MAX_TRACKS];
    uint16_t        active_ids[MAX_TRACKS];  /* Maps slot to track_id */
    uint16_t        id_to_slot[TRACK_HASH_SIZE];  /* Hash from track_id to slot */
    uint16_t        next_id;
    uint8_t         count;
    uint8_t         free_head;  /* Linked list of free slots */
} track_storage_t;

static track_storage_t g_tracks;

/* Initialize track storage */
static void track_storage_init(void) {
    memset(&g_tracks, 0, sizeof(g_tracks));
    g_tracks.next_id = 1;
    g_tracks.free_head = 0;
    
    /* Initialize free list */
    for (int i = 0; i < MAX_TRACKS - 1; i++) {
        g_tracks.tracks[i].state = TRACK_INVALID;
    }
    g_tracks.tracks[MAX_TRACKS - 1].state = TRACK_INVALID;
}

/* Hash function for track ID */
static inline uint16_t track_hash(uint16_t id) {
    return id & (TRACK_HASH_SIZE - 1);  /* Power of 2 mask */
}

/* Find track by ID - O(1) via hash */
static kalman_track_t* track_find(uint16_t track_id) {
    uint16_t hash = track_hash(track_id);
    uint16_t slot = g_tracks.id_to_slot[hash];
    if (slot < MAX_TRACKS && g_tracks.tracks[slot].track_id == track_id) {
        return &g_tracks.tracks[slot];
    }
    /* Fallback: linear search (should rarely happen) */
    for (int i = 0; i < MAX_TRACKS; i++) {
        if (g_tracks.tracks[i].track_id == track_id && 
            g_tracks.tracks[i].state != TRACK_INVALID) {
            return &g_tracks.tracks[i];
        }
    }
    return NULL;
}

/* Allocate a new track slot */
static int track_alloc_slot(void) {
    for (int i = 0; i < MAX_TRACKS; i++) {
        if (g_tracks.tracks[i].state == TRACK_INVALID) {
            return i;
        }
    }
    return -1;  /* No free slots */
}

/* Create a new track */
static kalman_track_t* track_create(float x, float y, uint8_t sensor_id) {
    if (g_tracks.count >= MAX_TRACKS - 1) return NULL;  /* Leave one slot margin */
    
    int slot = track_alloc_slot();
    if (slot < 0) return NULL;
    
    kalman_track_t *track = &g_tracks.tracks[slot];
    memset(track, 0, sizeof(kalman_track_t));
    
    track->track_id = g_tracks.next_id++;
    track->sensor_id = sensor_id;
    track->state = TRACK_NEW;
    track->age = 0;
    track->miss_count = 0;
    track->hit_count = 0;
    track->last_timestamp = 0;
    track->process_noise = 0.1f;
    track->measure_noise = 1.0f;
    track->state_vec[0] = x;
    track->state_vec[1] = y;
    track->state_vec[2] = 0;
    track->state_vec[3] = 0;
    
    mat4_identity(track->covariance);
    track->covariance[0][0] = 100.0f;
    track->covariance[1][1] = 100.0f;
    track->covariance[2][2] = 100.0f;
    track->covariance[3][3] = 100.0f;
    
    /* Add to hash table */
    uint16_t hash = track_hash(track->track_id);
    g_tracks.id_to_slot[hash] = slot;
    g_tracks.active_ids[slot] = track->track_id;
    g_tracks.count++;
    
    return track;
}

/* Remove track */
static void track_remove(kalman_track_t *track) {
    if (!track || track->state == TRACK_INVALID) return;
    
    uint16_t slot = track - g_tracks.tracks;
    if (slot >= MAX_TRACKS) return;
    
    /* Remove from hash */
    uint16_t hash = track_hash(track->track_id);
    g_tracks.id_to_slot[hash] = MAX_TRACKS;
    
    track->state = TRACK_INVALID;
    g_tracks.count--;
}

/*============================================================================
 * Kalman Filter Implementation
 *============================================================================*/

/*
 * Kalman Predict Step
 */
static void kalman_predict(kalman_track_t *track, float dt) {
    float F[4][4] = {
        {1, 0, dt, 0},
        {0, 1, 0,  dt},
        {0, 0, 1,  0},
        {0, 0, 0,  1}
    };
    
    float Q[4][4] = {0};
    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt3 * dt;
    
    Q[0][0] = dt4 / 4 * track->process_noise;
    Q[0][2] = dt3 / 2 * track->process_noise;
    Q[1][1] = dt4 / 4 * track->process_noise;
    Q[1][3] = dt3 / 2 * track->process_noise;
    Q[2][0] = dt3 / 2 * track->process_noise;
    Q[2][2] = dt2 * track->process_noise;
    Q[3][1] = dt3 / 2 * track->process_noise;
    Q[3][3] = dt2 * track->process_noise;
    
    /* Predict state: x = F * x */
    float new_state[4];
    new_state[0] = F[0][0] * track->state_vec[0] + F[0][2] * track->state_vec[2];
    new_state[1] = F[1][1] * track->state_vec[1] + F[1][3] * track->state_vec[3];
    new_state[2] = track->state_vec[2];
    new_state[3] = track->state_vec[3];
    memcpy(track->state_vec, new_state, sizeof(new_state));
    
    /* Predict covariance: P = F * P * F' + Q */
    float FP[4][4], FPF[4][4];
    
    /* FP = F * P (optimized for sparse F) */
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            FP[i][j] = F[i][0] * track->covariance[0][j] + 
                       F[i][2] * track->covariance[2][j];
            if (i == 1) {
                FP[i][j] = F[i][1] * track->covariance[1][j] + 
                          F[i][3] * track->covariance[3][j];
            }
        }
    }
    
    /* FPF = FP * F' (optimized) */
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            FPF[i][j] = FP[i][0] * F[j][0] + FP[i][2] * F[j][2];
            if (i < 2) {
                FPF[i][j] = FP[i][1] * F[j][1] + FP[i][3] * F[j][3];
            }
        }
    }
    
    mat4_add(track->covariance, (const float(*)[4])FPF, (const float(*)[4])Q);
}

/*
 * Kalman Update Step
 */
static void kalman_update(kalman_track_t *track, float zx, float zy) {
    /* Measurement matrix H (2x4): only position is measured */
    /* H = [[1,0,0,0], [0,1,0,0]] */
    
    float R = track->measure_noise;
    
    /* Innovation: y = z - H * x = z - position */
    float y0 = zx - track->state_vec[0];
    float y1 = zy - track->state_vec[1];
    
    /* Innovation covariance: S = H * P * H' + R = P[:2,:2] + R */
    float S00 = track->covariance[0][0] + R;
    float S01 = track->covariance[0][1];
    float S11 = track->covariance[1][1] + R;
    
    float det = S00 * S11 - S01 * S01;
    if (fabsf(det) < 1e-10f) {
        det = 1e-10f;  /* Prevent division by zero */
    }
    float inv_det = 1.0f / det;
    
    /* Kalman gain: K = P * H' * S^(-1) = P[:4,:2] * S^(-1) */
    float K00 = track->covariance[0][0] * S11 - track->covariance[0][1] * S01;
    float K01 = track->covariance[0][1] * S00 - track->covariance[0][0] * S01;
    float K10 = track->covariance[1][0] * S11 - track->covariance[1][1] * S01;
    float K11 = track->covariance[1][1] * S00 - track->covariance[1][0] * S01;
    float K20 = track->covariance[2][0] * S11 - track->covariance[2][1] * S01;
    float K21 = track->covariance[2][1] * S00 - track->covariance[2][0] * S01;
    float K30 = track->covariance[3][0] * S11 - track->covariance[3][1] * S01;
    float K31 = track->covariance[3][1] * S00 - track->covariance[3][0] * S01;
    
    K00 *= inv_det; K01 *= inv_det;
    K10 *= inv_det; K11 *= inv_det;
    K20 *= inv_det; K21 *= inv_det;
    K30 *= inv_det; K31 *= inv_det;
    
    /* Update state: x = x + K * y */
    track->state_vec[0] += K00 * y0 + K01 * y1;
    track->state_vec[1] += K10 * y0 + K11 * y1;
    track->state_vec[2] += K20 * y0 + K21 * y1;
    track->state_vec[3] += K30 * y0 + K31 * y1;
    
    /* Update covariance: P = (I - K * H) * P (simplified) */
    float IKH00 = 1.0f - K00;
    float IKH11 = 1.0f - K11;
    float new_cov00 = IKH00 * track->covariance[0][0];
    float new_cov01 = IKH00 * track->covariance[0][1];
    float new_cov02 = IKH00 * track->covariance[0][2];
    float new_cov03 = IKH00 * track->covariance[0][3];
    float new_cov11 = IKH11 * track->covariance[1][1];
    float new_cov12 = IKH11 * track->covariance[1][2];
    float new_cov13 = IKH11 * track->covariance[1][3];
    
    track->covariance[0][0] = new_cov00 - K01 * track->covariance[1][0];
    track->covariance[0][1] = new_cov01 - K01 * track->covariance[1][1];
    track->covariance[0][2] = new_cov02 - K01 * track->covariance[1][2];
    track->covariance[0][3] = new_cov03 - K01 * track->covariance[1][3];
    track->covariance[1][0] = track->covariance[0][1];
    track->covariance[1][1] = new_cov11 - K11 * track->covariance[1][1];
    track->covariance[1][2] = new_cov12 - K11 * track->covariance[1][2];
    track->covariance[1][3] = new_cov13 - K11 * track->covariance[1][3];
    /* Note: Simplified covariance update, full formula would be (I-KH)*P */
}

/*============================================================================
 * Track Lifecycle Management
 *============================================================================*/

void fusion_predict_all(float dt) {
    for (int i = 0; i < MAX_TRACKS; i++) {
        kalman_track_t *track = &g_tracks.tracks[i];
        if (track->state != TRACK_INVALID && track->state != TRACK_LOST) {
            kalman_predict(track, dt);
            track->miss_count++;
            track->age++;
        }
    }
}

uint16_t fusion_update(float x, float y, uint8_t sensor_id, float timestamp) {
    /* Find best matching track - O(n) scan but n is small */
    kalman_track_t *best_track = NULL;
    float best_dist = TRACK_GATE_DISTANCE;
    
    for (int i = 0; i < MAX_TRACKS; i++) {
        kalman_track_t *track = &g_tracks.tracks[i];
        if (track->state != TRACK_INVALID && 
            track->sensor_id == sensor_id &&
            track->state != TRACK_LOST) {
            
            float dx = track->state_vec[0] - x;
            float dy = track->state_vec[1] - y;
            float dist = sqrtf(dx * dx + dy * dy);
            
            if (dist < best_dist) {
                best_dist = dist;
                best_track = track;
            }
        }
    }
    
    if (best_track) {
        float dt = (timestamp > 0) ? (timestamp - best_track->last_timestamp) : 0.1f;
        if (dt > 1.0f) dt = 0.1f;
        
        kalman_predict(best_track, dt);
        kalman_update(best_track, x, y);
        
        best_track->last_timestamp = timestamp;
        best_track->miss_count = 0;
        best_track->hit_count++;
        
        if (best_track->hit_count >= 3) {
            best_track->state = TRACK_CONFIRMED;
        } else if (best_track->hit_count >= 1) {
            best_track->state = TRACK_TENTATIVE;
        }
        
        return best_track->track_id;
    } else {
        kalman_track_t *new_track = track_create(x, y, sensor_id);
        if (new_track) {
            new_track->last_timestamp = timestamp;
            return new_track->track_id;
        }
        return 0;
    }
}

void fusion_cleanup(void) {
    for (int i = 0; i < MAX_TRACKS; i++) {
        kalman_track_t *track = &g_tracks.tracks[i];
        if (track->state != TRACK_INVALID && track->miss_count > 10) {
            track_remove(track);
        }
    }
}

int fusion_get_track_count(void) {
    return g_tracks.count;
}

int fusion_get_tracks(object_track_t *tracks, int max_count) {
    int count = 0;
    for (int i = 0; i < MAX_TRACKS && count < max_count; i++) {
        kalman_track_t *track = &g_tracks.tracks[i];
        if (track->state != TRACK_INVALID && track->state != TRACK_LOST) {
            tracks[count].timestamp = (uint64_t)(track->last_timestamp * 1000);
            tracks[count].sensor_id = track->sensor_id;
            tracks[count].position_x = track->state_vec[0];
            tracks[count].position_y = track->state_vec[1];
            tracks[count].velocity_x = track->state_vec[2];
            tracks[count].velocity_y = track->state_vec[3];
            tracks[count].track_id = track->track_id;
            tracks[count].confidence = (track->hit_count > 3) ? 0.9f : 0.5f;
            tracks[count].object_class = 1;
            tracks[count].flags = track->state;
            count++;
        }
    }
    return count;
}

/*============================================================================
 * Public API Implementation
 *============================================================================*/

int fusion_kalman_update(processor_t *proc, object_track_t *input, object_track_t *output) {
    (void)proc;
    
    if (!input || !output) return -1;
    
    /* Initialize storage on first call */
    static bool initialized = false;
    if (!initialized) {
        track_storage_init();
        initialized = true;
    }
    
    float timestamp = input->timestamp / 1000.0f;
    
    uint16_t track_id = fusion_update(
        input->position_x, 
        input->position_y, 
        input->sensor_id,
        timestamp
    );
    
    if (track_id > 0) {
        kalman_track_t *track = track_find(track_id);
        if (track) {
            memcpy(output, input, sizeof(object_track_t));
            output->track_id = track->track_id;
            output->position_x = track->state_vec[0];
            output->position_y = track->state_vec[1];
            output->velocity_x = track->state_vec[2];
            output->velocity_y = track->state_vec[3];
            output->confidence = (track->state == TRACK_CONFIRMED) ? 0.9f : 0.6f;
            return 0;
        }
    }
    
    return -1;
}

/* Moving Average Filter */
int filter_moving_average(float *data, int size, int window) {
    if (!data || size <= 0 || window <= 0) return -1;
    if (window > size) window = size;

    float *temp = malloc(size * sizeof(float));
    if (!temp) return -1;

    for (int i = 0; i < size; i++) {
        float sum = 0;
        int count = 0;
        
        int start = (i - window/2 < 0) ? 0 : i - window/2;
        int end = (i + window/2 >= size) ? size - 1 : i + window/2;
        
        for (int j = start; j <= end; j++) {
            if (data[j] != 0) {
                sum += data[j];
                count++;
            }
        }
        
        temp[i] = (count > 0) ? sum / count : data[i];
    }

    memcpy(data, temp, size * sizeof(float));
    free(temp);
    return 0;
}

/* Median Filter */
int filter_median(float *data, int size) {
    if (!data || size <= 0) return -1;

    float *temp = malloc(size * sizeof(float));
    if (!temp) return -1;

    int window = 5;
    int half = window / 2;

    for (int i = 0; i < size; i++) {
        float window_data[10];
        int count = 0;

        int start = (i - half < 0) ? 0 : i - half;
        int end = (i + half >= size) ? size - 1 : i + half;

        for (int j = start; j <= end; j++) {
            if (data[j] != 0) {
                window_data[count++] = data[j];
            }
        }

        if (count > 0) {
            for (int a = 0; a < count - 1; a++) {
                for (int b = a + 1; b < count; b++) {
                    if (window_data[a] > window_data[b]) {
                        float t = window_data[a];
                        window_data[a] = window_data[b];
                        window_data[b] = t;
                    }
                }
            }
            temp[i] = window_data[count / 2];
        } else {
            temp[i] = data[i];
        }
    }

    memcpy(data, temp, size * sizeof(float));
    free(temp);
    return 0;
}
