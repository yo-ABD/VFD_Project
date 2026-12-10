#include <stdio.h>
#include <math.h>
#include <string.h>
#include "foc_controller.h"
#include "drive_state.h"
#include "fault_manager.h"
#include "nvm.h"

/* ================================================================
 * MOTOR MODEL PARAMETERS
 * ================================================================ */
static const float MOTOR_RS    = 1.0f;
static const float MOTOR_LS    = 0.005f;
static const float MOTOR_OMEGA = FOC_OMEGA_DEFAULT;

/* ================================================================
 * MOTOR MODEL
 * ================================================================ */
void motor_model(float Vd, float Vq,
                 float &Id, float &Iq)
{
    float dId_dt = (Vd - MOTOR_RS * Id + MOTOR_OMEGA * MOTOR_LS * Iq) / MOTOR_LS;
    float dIq_dt = (Vq - MOTOR_RS * Iq - MOTOR_OMEGA * MOTOR_LS * Id) / MOTOR_LS;
    Id += dId_dt * FOC_DT;
    Iq += dIq_dt * FOC_DT;
}

/* ================================================================
 * WRITE CSV HEADER
 * ================================================================ */
void write_header(FILE* f)
{
    fprintf(f, "scenario,step,timestamp_ms,theta,"
               "Ia,Ib,Ialpha,Ibeta,"
               "Id,Iq,Id_error,Iq_error,"
               "Vd,Vq,Valpha,Vbeta,"
               "CCR1,CCR2,CCR3,"
               "Iq_ref,state\n");
}

/* ================================================================
 * WRITE ONE ROW
 * ================================================================ */
void write_row(FILE* f, const char* scenario, int step,
               float Iq_ref)
{
    float Ia, Ib, Ialpha, Ibeta;
    float Id, Iq, Vd, Vq, Valpha, Vbeta, theta;
    foc_get_full_state(Ia, Ib, Ialpha, Ibeta,
                       Id, Iq, Vd, Vq,
                       Valpha, Vbeta, theta);

    uint32_t CCR1, CCR2, CCR3;
    mock_pwm_read(CCR1, CCR2, CCR3);

    float Id_error = FOC_ID_REF - Id;
    float Iq_error = Iq_ref - Iq;
    int   state    = (int)drive_get_state();
    float ts_ms    = step * FOC_DT * 1000.0f;

    fprintf(f, "%s,%d,%.3f,%.4f,"
               "%.4f,%.4f,%.4f,%.4f,"
               "%.4f,%.4f,%.4f,%.4f,"
               "%.4f,%.4f,%.4f,%.4f,"
               "%u,%u,%u,"
               "%.2f,%d\n",
            scenario, step, ts_ms, theta,
            Ia, Ib, Ialpha, Ibeta,
            Id, Iq, Id_error, Iq_error,
            Vd, Vq, Valpha, Vbeta,
            CCR1, CCR2, CCR3,
            Iq_ref, state);
}

/* ================================================================
 * SCENARIO 1 — Normal ramp up
 * Iq_ref = 5A, 1000 steps
 * Watch Iq converge, Id stay near zero
 * ================================================================ */
void scenario_ramp_up(FILE* f)
{
    printf("[SIM] Scenario 1: Normal ramp up\n");

    foc_init(1.0f, 10.0f, 1.0f, 10.0f, MOTOR_OMEGA);
    foc_set_Iq_ref(5.0f);
    mock_gpio_set_enable(true);
    drive_init();
    drive_transition(STATE_READY);
    drive_transition(STATE_RUNNING);

    float Id_motor = 0.0f;
    float Iq_motor = 0.0f;

    for (int step = 0; step < 1000; step++)
    {
        foc_step();

        float Id, Iq, Vd, Vq, theta;
        foc_get_state(Id, Iq, Vd, Vq, theta);

        motor_model(Vd, Vq, Id_motor, Iq_motor);
        foc_set_feedback(Id_motor, Iq_motor);

        write_row(f, "ramp_up", step, 5.0f);
    }

    printf("[SIM] Scenario 1 done. Final Id=%.3f Iq=%.3f\n",
           Id_motor, Iq_motor);
}

/* ================================================================
 * SCENARIO 2 — Speed reference change
 * Start at 3A, change to 7A at step 500
 * Watch Iq track new reference
 * ================================================================ */
void scenario_speed_change(FILE* f)
{
    printf("[SIM] Scenario 2: Speed reference change\n");

    foc_init(1.0f, 10.0f, 1.0f, 10.0f, MOTOR_OMEGA);
    foc_set_Iq_ref(3.0f);
    mock_gpio_set_enable(true);
    drive_init();
    drive_transition(STATE_READY);
    drive_transition(STATE_RUNNING);

    float Id_motor = 0.0f;
    float Iq_motor = 0.0f;
    float Iq_ref   = 3.0f;

    for (int step = 0; step < 1000; step++)
    {
        if (step == 500)
        {
            Iq_ref = 7.0f;
            foc_set_Iq_ref(7.0f);
            printf("[SIM]   Step 500 — Iq_ref changed to 7A\n");
        }

        foc_step();

        float Id, Iq, Vd, Vq, theta;
        foc_get_state(Id, Iq, Vd, Vq, theta);

        motor_model(Vd, Vq, Id_motor, Iq_motor);
        foc_set_feedback(Id_motor, Iq_motor);

        write_row(f, "speed_change", step, Iq_ref);
    }

    printf("[SIM] Scenario 2 done.\n");
}

/* ================================================================
 * SCENARIO 3 — STO fault mid run
 * Run to step 400, STO triggered, verify freeze
 * ================================================================ */
void scenario_sto_fault(FILE* f)
{
    printf("[SIM] Scenario 3: STO fault\n");

    foc_init(1.0f, 10.0f, 1.0f, 10.0f, MOTOR_OMEGA);
    foc_set_Iq_ref(5.0f);
    mock_gpio_set_enable(true);
    drive_init();
    drive_transition(STATE_READY);
    drive_transition(STATE_RUNNING);

    float Id_motor = 0.0f;
    float Iq_motor = 0.0f;

    for (int step = 0; step < 600; step++)
    {
        if (step == 400)
        {
            mock_gpio_set_STO(true);
            printf("[SIM]   Step 400 — STO triggered\n");
        }

        foc_step();

        float Id, Iq, Vd, Vq, theta;
        foc_get_state(Id, Iq, Vd, Vq, theta);

        if (!mock_gpio_read_STO())
        {
            motor_model(Vd, Vq, Id_motor, Iq_motor);
            foc_set_feedback(Id_motor, Iq_motor);
        }

        write_row(f, "sto_fault", step, 5.0f);
    }

    printf("[SIM] Scenario 3 done.\n");
}

/* ================================================================
 * SCENARIO 4 — Stress test
 * 10000 steps, rapid reference changes
 * ================================================================ */
void scenario_stress(FILE* f)
{
    printf("[SIM] Scenario 4: Stress test 10000 steps\n");

    foc_init(1.0f, 10.0f, 1.0f, 10.0f, MOTOR_OMEGA);
    foc_set_Iq_ref(5.0f);
    mock_gpio_set_enable(true);
    drive_init();
    drive_transition(STATE_READY);
    drive_transition(STATE_RUNNING);

    float Id_motor = 0.0f;
    float Iq_motor = 0.0f;
    float Iq_ref   = 5.0f;

    for (int step = 0; step < 10000; step++)
    {
        /* Change reference every 2000 steps */
        if (step == 2000) { Iq_ref = 2.0f; foc_set_Iq_ref(2.0f); }
        if (step == 4000) { Iq_ref = 8.0f; foc_set_Iq_ref(8.0f); }
        if (step == 6000) { Iq_ref = 1.0f; foc_set_Iq_ref(1.0f); }
        if (step == 8000) { Iq_ref = 5.0f; foc_set_Iq_ref(5.0f); }

        foc_step();

        float Id, Iq, Vd, Vq, theta;
        foc_get_state(Id, Iq, Vd, Vq, theta);

        motor_model(Vd, Vq, Id_motor, Iq_motor);
        foc_set_feedback(Id_motor, Iq_motor);

        /* Write every 10 steps to keep CSV manageable */
        if (step % 10 == 0)
        {
            write_row(f, "stress", step, Iq_ref);
        }
    }

    printf("[SIM] Scenario 4 done.\n");
}

/* ================================================================
 * MAIN
 * ================================================================ */
int main()
{
    printf("========================================\n");
    printf("  FOC Simulation Output\n");
    printf("  Writing results to sim_results.csv\n");
    printf("========================================\n\n");

    FILE* f = fopen("sim_results.csv", "w");
    if (!f)
    {
        printf("ERROR: Cannot open sim_results.csv\n");
        return 1;
    }

    write_header(f);

    scenario_ramp_up(f);
    scenario_speed_change(f);
    scenario_sto_fault(f);
    scenario_stress(f);

    fclose(f);

    printf("\n========================================\n");
    printf("  Done. Results in sim_results.csv\n");
    printf("========================================\n");

    return 0;
}