
/*
 * Include Files
 *
 */
#if defined(MATLAB_MEX_FILE)
#include "tmwtypes.h"
#include "simstruc_types.h"
#else
#define SIMPLIFIED_RTWTYPES_COMPATIBILITY
#include "rtwtypes.h"
#undef SIMPLIFIED_RTWTYPES_COMPATIBILITY
#endif



/* %%%-SFUNWIZ_wrapper_includes_Changes_BEGIN --- EDIT HERE TO _END */
#include <math.h>
/* %%%-SFUNWIZ_wrapper_includes_Changes_END --- EDIT HERE TO _BEGIN */
#define u_width 1
#define u_1_width 1
#define y_width 1
#define y_1_width 1
#define y_2_width 1
#define y_3_width 1
#define y_4_width 1
#define y_5_width 1

/*
 * Create external references here.  
 *
 */
/* %%%-SFUNWIZ_wrapper_externs_Changes_BEGIN --- EDIT HERE TO _END */
#define MEAS_TICKS       80      /* 40 ms przy Ts = 0.0005 s */
#define REG_TICKS       160      /* 80 ms przy Ts = 0.0005 s (jak w STM32) */
#define MIN_HOLD_TICKS  500      /* 250 ms minimalnego podtrzymania stopnia */
#define CYCLE_TICKS   84000      /* 42 s - koniec cyklu */

#define IDLE_STAGE        0      /* W spoczynku pe³ne od³¹czenie baterii (k = 0) */
#define P_IDLE_OFF     0.60      /* P < 0.60 W -> natychmiastowe zejœcie do k = 0 [W] */
#define Q_RESERVE      0.35      /* Minimalny zapas indukcyjny w sieci [var] */
#define Q_HYST_UP      0.10      /* Histereza prze³¹czenia w górê [var] */
#define Q_HYST_DOWN    0.20      /* Histereza prze³¹czenia w dó³ [var] */
#define Q_CAP_LIMIT   -0.15      /* Awaryjny zrzut przy mocy pojemnoœciowej [var] */
#define S_MIN_COSPHI   0.50      /* Odciêcie biegu ja³owego dla cos_phi [VA] */

/* Moce bierne stopni TSC (0, 4, 10, 14, 20, 24, 30, 34 uF) dla U_ref = 23.5 V, 50 Hz */
static const double Q_STAGES[8] = {
    0.0000, 0.6940, 1.7349, 2.4289, 3.4699, 4.1639, 5.2048, 5.8988
};

static int stage            = IDLE_STAGE;
static int total_tick       = 0;
static int meas_cnt         = 0;
static int reg_cnt          = 0;
static int last_switch_tick = -1000;
static double P_hold        = 0.0;
static double Q_hold        = 0.0;
/* %%%-SFUNWIZ_wrapper_externs_Changes_END --- EDIT HERE TO _BEGIN */

/*
 * Start function
 *
 */
extern void kompensacja_Start_wrapper(void);

void kompensacja_Start_wrapper(void)
{
/* %%%-SFUNWIZ_wrapper_Start_Changes_BEGIN --- EDIT HERE TO _END */
stage            = IDLE_STAGE;
total_tick       = 0;
meas_cnt         = 0;
reg_cnt          = 0;
last_switch_tick = -1000;
P_hold           = 0.0;
Q_hold           = 0.0;
/* %%%-SFUNWIZ_wrapper_Start_Changes_END --- EDIT HERE TO _BEGIN */
}
/*
 * Output function
 *
 */
extern void kompensacja_Outputs_wrapper(const real_T *P_in,
			const real_T *Q_in,
			uint8_T *cap_stage,
			real_T *cos_phi_out,
			real_T *T1,
			real_T *T2,
			real_T *T3,
			real_T *Stopien_C);

void kompensacja_Outputs_wrapper(const real_T *P_in,
			const real_T *Q_in,
			uint8_T *cap_stage,
			real_T *cos_phi_out,
			real_T *T1,
			real_T *T2,
			real_T *T3,
			real_T *Stopien_C)
{
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_BEGIN --- EDIT HERE TO _END */
total_tick++;

/* 1. Próbkowanie pomiarów co 40 ms */
meas_cnt++;
if (meas_cnt >= MEAS_TICKS) {
    meas_cnt = 0;
    P_hold = P_in[0];
    Q_hold = Q_in[0];
}

/* 2. Kontrola koñca cyklu (po 42 s od³¹czenie baterii) */
if (total_tick >= CYCLE_TICKS) {
    stage = 0;
} else {
    /* 3. Decyzja regulatora co 80 ms (lustrzane odbicie main.c z STM32) */
    reg_cnt++;
    if (reg_cnt >= REG_TICKS) {
        reg_cnt = 0;

        if (fabs(P_hold) < P_IDLE_OFF) {
            if (stage != 0) {
                stage            = 0;
                last_switch_tick = total_tick;
                meas_cnt         = 0; /* Nowe okno 40 ms po prze³¹czeniu */
            }
        } else {
            int hold_elapsed  = ((total_tick - last_switch_tick) >= MIN_HOLD_TICKS) ? 1 : 0;
            int cap_emergency = (Q_hold < Q_CAP_LIMIT) ? 1 : 0;

            if (hold_elapsed || cap_emergency) {
                double Q_load_est = Q_hold + Q_STAGES[stage];
                int next_k = stage;

                /* A) Przejœcie W GÓRÊ z zapasem (Q_RESERVE + Q_HYST_UP = 0.45 var) */
                int up_k = stage;
                for (int k = stage + 1; k <= 7; k++) {
                    if ((Q_STAGES[k] + Q_RESERVE + Q_HYST_UP) <= Q_load_est) {
                        up_k = k;
                    }
                }

                if ((up_k > stage) && !cap_emergency) {
                    next_k = up_k;
                } else if (cap_emergency ||
                           (Q_load_est < (Q_STAGES[stage] + Q_RESERVE - Q_HYST_DOWN))) {
                    /* B) Przejœcie W DÓ£ (a¿ do k = 0) */
                    int down_k = 0;
                    for (int k = 0; k <= 7; k++) {
                        if ((Q_STAGES[k] + Q_RESERVE) <= Q_load_est) {
                            down_k = k;
                        }
                    }
                    if (cap_emergency && (down_k >= stage) && (stage > 0)) {
                        down_k = stage - 1;
                    }
                    next_k = down_k;
                }

                if (next_k != stage) {
                    stage            = next_k;
                    last_switch_tick = total_tick;
                    meas_cnt         = 0; /* Pomiñ stan przejœciowy 40 ms */
                }
            }
        }
    }
}

/* 4. Wspó³czynnik mocy cos_phi_out (z odciêciem biegu ja³owego) */
double s_val = sqrt(P_in[0] * P_in[0] + Q_in[0] * Q_in[0]);
if (s_val > S_MIN_COSPHI) {
    double c = fabs(P_in[0]) / s_val;
    cos_phi_out[0] = (c > 1.0) ? 1.0 : c;
} else {
    cos_phi_out[0] = 1.0;
}

/* 5. Wyjœcia stopnia i kodowanie binarne na triaki T1, T2, T3 */
cap_stage[0] = (uint8_T)stage;
T1[0]        = (double)(stage & 1);
T2[0]        = (double)((stage >> 1) & 1);
T3[0]        = (double)((stage >> 2) & 1);
Stopien_C[0] = (double)stage;
/* %%%-SFUNWIZ_wrapper_Outputs_Changes_END --- EDIT HERE TO _BEGIN */
}


