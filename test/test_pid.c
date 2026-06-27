/**
 * test_pid.c -- PID Controller Unit Tests
 *
 * Build: g++ -I mock -I ../components/controller -I ../components/lib -o build\test_pid.exe test_pid.c
 * Run:   build\test_pid.exe
 */
#include <stdio.h>
#include <math.h>
#include "../components/controller/pid.c"

static int tests_passed  = 0;
static int tests_failed  = 0;
static int asserts_total = 0;

#define TEST_CHECK(cond, msg)                                                      \
    do {                                                                           \
        asserts_total++;                                                           \
        if (!(cond)) {                                                             \
            printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg);               \
            tests_failed++;                                                        \
            return;                                                                \
        }                                                                          \
    } while(0)

#define TEST_FLOAT_EQ(a, b, tol, msg)                                              \
    do {                                                                           \
        asserts_total++;                                                           \
        float _a_ = (a), _b_ = (b);                                                \
        if (fabsf(_a_ - _b_) > (tol)) {                                            \
            printf("  [FAIL] %s:%d: %s (got %.4f, expected %.4f)\n",               \
                    __FILE__, __LINE__, msg, _a_, _b_);                            \
            tests_failed++;                                                        \
            return;                                                                \
        }                                                                          \
    } while(0)

#define TEST_RUN(name)                                                             \
    do {                                                                           \
        printf("  >> %s ... ", #name);                                              \
        int _pf = tests_failed;                                                    \
        test_##name();                                                             \
        printf("%s\n", (_pf == tests_failed) ? "PASS" : "FAIL");                   \
        if (_pf == tests_failed) tests_passed++;                                   \
    } while(0)

static void test_init_ok(void) {
    pid_type_def pid;
    const float k[3] = {2.0f, 1.0f, 0.5f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    TEST_CHECK(pid.mode == PID_POSITION, "mode should be POSITION");
    TEST_FLOAT_EQ(pid.Kp, 2.0f, 1e-6f, "Kp");
    TEST_FLOAT_EQ(pid.Ki, 1.0f, 1e-6f, "Ki");
    TEST_FLOAT_EQ(pid.Kd, 0.5f, 1e-6f, "Kd");
    TEST_FLOAT_EQ(pid.max_out, 100.0f, 1e-6f, "max_out");
    TEST_FLOAT_EQ(pid.max_iout, 50.0f, 1e-6f, "max_iout");
    TEST_FLOAT_EQ(pid.out, 0.0f, 1e-6f, "initial out=0");
}

static void test_init_null(void) {
    PID_init(NULL, PID_POSITION, NULL, 10, 5);
    PID_init(NULL, PID_DELTA, NULL, 10, 5);
    TEST_CHECK(1, "NULL pointers handled safely");
}

static void test_position_step(void) {
    pid_type_def pid;
    const float k[3] = {2.0f, 1.0f, 0.5f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    float out = PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(out, 35.0f, 1e-4f, "step1: P=20 I=10 D=5 => 35");
    out = PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(out, 40.0f, 1e-4f, "step2: P=20 I=20 D=0 => 40");
    out = PID_calc(&pid, 5.0f, 10.0f);
    TEST_FLOAT_EQ(out, 32.5f, 1e-4f, "step3: half-error => 32.5");
    PID_clear(&pid);
    out = PID_calc(&pid, 10.0f, 10.0f);
    TEST_FLOAT_EQ(out, 0.0f, 1e-4f, "zero-error => 0");
}

static void test_delta_step(void) {
    pid_type_def pid;
    const float k[3] = {2.0f, 1.0f, 0.5f};
    PID_init(&pid, PID_DELTA, k, 100.0f, 50.0f);
    float out = PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(out, 35.0f, 1e-4f, "delta step1 = 35");
    out = PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(out, 40.0f, 1e-4f, "delta step2 = 40");
}

static void test_integral_limit(void) {
    pid_type_def pid;
    const float k[3] = {0.0f, 100.0f, 0.0f};
    PID_init(&pid, PID_POSITION, k, 200.0f, 5.0f);
    for (int i = 0; i < 10; i++) PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(pid.Iout, 5.0f, 1e-4f, "I limited to max_iout=5");
}

static void test_output_limit(void) {
    pid_type_def pid;
    const float k[3] = {100.0f, 0.0f, 0.0f};
    PID_init(&pid, PID_POSITION, k, 50.0f, 999.0f);
    float out = PID_calc(&pid, 0.0f, 10.0f);
    TEST_FLOAT_EQ(out, 50.0f, 1e-4f, "out limited to max_out=50");
}

static void test_zero_gain(void) {
    pid_type_def pid;
    const float k[3] = {0.0f, 0.0f, 0.0f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    for (int i = 0; i < 5; i++)
        TEST_FLOAT_EQ(PID_calc(&pid, 0.0f, 999.0f), 0.0f, 1e-6f, "zero gain => 0");
}

static void test_clear_state(void) {
    pid_type_def pid;
    const float k[3] = {2.0f, 1.0f, 0.5f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    PID_calc(&pid, 0.0f, 10.0f);
    PID_calc(&pid, 0.0f, 10.0f);
    PID_clear(&pid);
    TEST_FLOAT_EQ(pid.out, 0.0f, 1e-6f, "clear => out=0");
    TEST_FLOAT_EQ(pid.error[0], 0.0f, 1e-6f, "clear => error=0");
    TEST_FLOAT_EQ(pid.set, 0.0f, 1e-6f, "clear => set=0");
}

static void test_clear_null(void) {
    PID_clear(NULL);
    TEST_CHECK(1, "PID_clear(NULL) safe");
}

static void test_circle_angle(void) {
    pid_type_def pid;
    const float k[3] = {1.0f, 0.1f, 0.0f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    float target = 170.0f * PI / 180.0f;
    float cur    = -170.0f * PI / 180.0f;
    circle_PID_calc(&pid, cur, target);
    TEST_CHECK(pid.error[0] < 0, "wraps to short path (negative)");
}

static void test_steady_state(void) {
    pid_type_def pid;
    const float k[3] = {1.0f, 0.2f, 0.0f};
    PID_init(&pid, PID_POSITION, k, 100.0f, 50.0f);
    float out = 0;
    for (int i = 0; i < 100; i++) out = PID_calc(&pid, 10.0f, 10.0f);
    TEST_FLOAT_EQ(out, 0.0f, 1e-4f, "steady state => 0");
}

static void test_large_step(void) {
    pid_type_def pid;
    const float k[3] = {0.5f, 0.1f, 0.2f};
    PID_init(&pid, PID_POSITION, k, 200.0f, 100.0f);
    float out = PID_calc(&pid, 0.0f, 1000.0f);
    TEST_FLOAT_EQ(out, 200.0f, 1e-4f, "large step clamped to max_out");
    TEST_FLOAT_EQ(pid.Iout, 100.0f, 1e-4f, "I clamped to max_iout");
}

int main(void) {
    printf("\n==== PID Controller Unit Tests ====\n");
    printf("Source: ../components/controller/pid.c\n\n");

    TEST_RUN(init_ok);
    TEST_RUN(init_null);
    TEST_RUN(position_step);
    TEST_RUN(delta_step);
    TEST_RUN(integral_limit);
    TEST_RUN(output_limit);
    TEST_RUN(zero_gain);
    TEST_RUN(clear_state);
    TEST_RUN(clear_null);
    TEST_RUN(circle_angle);
    TEST_RUN(steady_state);
    TEST_RUN(large_step);

    printf("\n-----------------------------------\n");
    printf("  Assertions: %d\n", asserts_total);
    printf("  Passed:     %d / 12\n", tests_passed);
    printf("  Failed:     %d\n", tests_failed);
    printf("  Result:     %s\n", (tests_failed == 0) ? "ALL PASS" : "SOME FAILED");
    printf("-----------------------------------\n");

    printf("\nPress ENTER to exit...");
    while (getchar() != '\n' && getchar() != EOF) {}
    getchar();
    return tests_failed > 0 ? 1 : 0;
}
