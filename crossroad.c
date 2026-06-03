#include "crossroad.h"
#include "hw2_output.h"
#include <pthread.h>
#include <stdlib.h>

typedef struct WaitNode {
    long long ticket;
    struct WaitNode* next;
} WaitNode;

static pthread_mutex_t g_mutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_cv = PTHREAD_COND_INITIALIZER;

static int g_h_lanes = 0;
static int g_v_lanes = 0;

static int* g_h_pri = NULL;
static int* g_v_pri = NULL;

static int* g_h_driving = NULL;
static int* g_v_driving = NULL;

static WaitNode** g_h_head = NULL;
static WaitNode** g_h_tail = NULL;
static WaitNode** g_v_head = NULL;
static WaitNode** g_v_tail = NULL;

static int* g_h_waiting_count = NULL;
static int* g_v_waiting_count = NULL;

static int g_current_direction = -1;
static int g_total_driving = 0;

static long long g_next_ticket = 1;

static WaitNode* make_node(long long ticket) {
    WaitNode* n = (WaitNode*)malloc(sizeof(WaitNode));
    if (n == NULL) {
        exit(EXIT_FAILURE);
    }
    n->ticket = ticket;
    n->next = NULL;
    return n;
}

static void enqueue_lane(Direction dir, int lane, long long ticket) {
    WaitNode* n = make_node(ticket);

    if (dir == DIR_HORIZONTAL) {
        if (g_h_tail[lane] == NULL) {
            g_h_head[lane] = n;
            g_h_tail[lane] = n;
        } else {
            g_h_tail[lane]->next = n;
            g_h_tail[lane] = n;
        }
        g_h_waiting_count[lane]++;
    } else {
        if (g_v_tail[lane] == NULL) {
            g_v_head[lane] = n;
            g_v_tail[lane] = n;
        } else {
            g_v_tail[lane]->next = n;
            g_v_tail[lane] = n;
        }
        g_v_waiting_count[lane]++;
    }
}

static void dequeue_lane(Direction dir, int lane) {
    WaitNode* tmp;

    if (dir == DIR_HORIZONTAL) {
        tmp = g_h_head[lane];
        if (tmp != NULL) {
            g_h_head[lane] = tmp->next;
            if (g_h_head[lane] == NULL) {
                g_h_tail[lane] = NULL;
            }
            free(tmp);
            g_h_waiting_count[lane]--;
        }
    } else {
        tmp = g_v_head[lane];
        if (tmp != NULL) {
            g_v_head[lane] = tmp->next;
            if (g_v_head[lane] == NULL) {
                g_v_tail[lane] = NULL;
            }
            free(tmp);
            g_v_waiting_count[lane]--;
        }
    }
}

static long long lane_front_ticket(Direction dir, int lane) {
    if (dir == DIR_HORIZONTAL) {
        if (g_h_head[lane] == NULL) return -1;
        return g_h_head[lane]->ticket;
    } else {
        if (g_v_head[lane] == NULL) return -1;
        return g_v_head[lane]->ticket;
    }
}

static int is_front_of_lane(Direction dir, int lane, long long ticket) {
    return lane_front_ticket(dir, lane) == ticket;
}

static int same_lane_clear(Direction dir, int lane) {
    if (dir == DIR_HORIZONTAL) {
        return g_h_driving[lane] == 0;
    } else {
        return g_v_driving[lane] == 0;
    }
}

static int direction_compatible(Direction dir) {
    if (g_total_driving == 0) return 1;
    return g_current_direction == (int)dir;
}


static int blocked_by_crossing_waiters(Direction dir, int lane, long long my_ticket) {
    int my_pri;
    int i;

    if (dir == DIR_HORIZONTAL) {
        my_pri = g_h_pri[lane];

        for (i = 0; i < g_v_lanes; i++) {
            if (g_v_waiting_count[i] > 0) {
                long long other_ticket = lane_front_ticket(DIR_VERTICAL, i);
                int other_pri = g_v_pri[i];

                if (other_pri > my_pri) {
                    return 1;
                }

                if (other_pri == my_pri && other_ticket < my_ticket) {
                    return 1;
                }
            }
        }
    } else {
        my_pri = g_v_pri[lane];

        for (i = 0; i < g_h_lanes; i++) {
            if (g_h_waiting_count[i] > 0) {
                long long other_ticket = lane_front_ticket(DIR_HORIZONTAL, i);
                int other_pri = g_h_pri[i];

                if (other_pri > my_pri) {
                    return 1;
                }

                if (other_pri == my_pri && other_ticket < my_ticket) {
                    return 1;
                }
            }
        }
    }

    return 0;
}

static int can_enter_now(Direction dir, int lane, long long ticket) {
    if (!is_front_of_lane(dir, lane, ticket)) {
        return 0;
    }

    if (!same_lane_clear(dir, lane)) {
        return 0;
    }

    if (!direction_compatible(dir)) {
        return 0;
    }

    if (blocked_by_crossing_waiters(dir, lane, ticket)) {
        return 0;
    }

    return 1;
}


void initialize_crossroad(int h_lanes, int v_lanes, int* h_pri, int* v_pri) {
    int i;

    g_h_lanes = h_lanes;
    g_v_lanes = v_lanes;

    /* Make our own copies of priorities */
    g_h_pri = (int*)malloc(g_h_lanes * sizeof(int));
    g_v_pri = (int*)malloc(g_v_lanes * sizeof(int));
    if (g_h_pri == NULL || g_v_pri == NULL) {
        exit(EXIT_FAILURE);
    }

    for (i = 0; i < g_h_lanes; i++) {
        g_h_pri[i] = h_pri[i];
    }
    for (i = 0; i < g_v_lanes; i++) {
        g_v_pri[i] = v_pri[i];
    }

    g_h_driving = (int*)calloc(g_h_lanes, sizeof(int));
    g_v_driving = (int*)calloc(g_v_lanes, sizeof(int));

    g_h_waiting_count = (int*)calloc(g_h_lanes, sizeof(int));
    g_v_waiting_count = (int*)calloc(g_v_lanes, sizeof(int));

    g_h_head = (WaitNode**)calloc(g_h_lanes, sizeof(WaitNode*));
    g_h_tail = (WaitNode**)calloc(g_h_lanes, sizeof(WaitNode*));
    g_v_head = (WaitNode**)calloc(g_v_lanes, sizeof(WaitNode*));
    g_v_tail = (WaitNode**)calloc(g_v_lanes, sizeof(WaitNode*));

    if (g_h_driving == NULL || g_v_driving == NULL ||
        g_h_waiting_count == NULL || g_v_waiting_count == NULL ||
        g_h_head == NULL || g_h_tail == NULL ||
        g_v_head == NULL || g_v_tail == NULL) {
        exit(EXIT_FAILURE);
    }

    for (i = 0; i < g_h_lanes; i++) {
        g_h_driving[i] = 0;
        g_h_waiting_count[i] = 0;
        g_h_head[i] = NULL;
        g_h_tail[i] = NULL;
    }

    for (i = 0; i < g_v_lanes; i++) {
        g_v_driving[i] = 0;
        g_v_waiting_count[i] = 0;
        g_v_head[i] = NULL;
        g_v_tail[i] = NULL;
    }

    g_current_direction = -1;
    g_total_driving = 0;
    g_next_ticket = 1;
}

void arrive_crossroad(int car_id, Direction dir, int lane) {
    long long my_ticket;

    pthread_mutex_lock(&g_mutex);

    /* Must be logged inside the critical section */
    hw2_write_output(car_id, ET_ARRIVE, dir, lane);

    my_ticket = g_next_ticket++;
    enqueue_lane(dir, lane, my_ticket);

    while (!can_enter_now(dir, lane, my_ticket)) {
        pthread_cond_wait(&g_cv, &g_mutex);
    }

    dequeue_lane(dir, lane);

    if (g_total_driving == 0) {
        g_current_direction = (int)dir;
    }

    g_total_driving++;

    if (dir == DIR_HORIZONTAL) {
        g_h_driving[lane]++;
    } else {
        g_v_driving[lane]++;
    }

    hw2_write_output(car_id, ET_ENTER, dir, lane);

    pthread_cond_broadcast(&g_cv);

    pthread_mutex_unlock(&g_mutex);
}

void exit_crossroad(int car_id, Direction dir, int lane) {
    pthread_mutex_lock(&g_mutex);

    if (dir == DIR_HORIZONTAL) {
        if (g_h_driving[lane] > 0) {
            g_h_driving[lane]--;
        }
    } else {
        if (g_v_driving[lane] > 0) {
            g_v_driving[lane]--;
        }
    }

    if (g_total_driving > 0) {
        g_total_driving--;
    }

    if (g_total_driving == 0) {
        g_current_direction = -1;
    }

    hw2_write_output(car_id, ET_EXIT, dir, lane);

    pthread_cond_broadcast(&g_cv);

    pthread_mutex_unlock(&g_mutex);
}