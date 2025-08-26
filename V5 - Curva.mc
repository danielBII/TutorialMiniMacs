#include <SysDef.mh>
#include "..\..\..\..\..\..\SDK\SDK_ApossC.mc"

// Definição dos eixos para os dois motores
#define AXIS1_NO 0
#define AXIS2_NO 1

// Configurações do motor (valores do datasheet)
#define ECMAX_CONTROLMODE       HWAMP_MODE_POS_VEL_CUR
#define ECMAX_HALL_ALIGNMENT    HALL_ALIGNMENT_120DEGREE
#define ECMAX_HALL_DIRECT       -1
#define ECMAX_POLEPAIRS         1
#define ECMAX_CONTCUR           4720
#define ECMAX_MAXCUR            6000
#define ECMAX_THERMAL_TIME      2760
#define ECMAX_MAX_RPM           4000
#define ECMAX_VELRES            ECMAX_MAX_RPM

#define ECMAX_RAMPTYPE          RAMPTYPE_JERKLIMITED
#define ECMAX_RAMPMIN           100
#define ECMAX_JERKMIN           100
#define ECMAX_POSERR            0

#define ECMAX_DIRECTION         -1
#define ECMAX_KPROP             0
#define ECMAX_KINT              0
#define ECMAX_KDER              0
#define ECMAX_KILIM             1000
#define ECMAX_KILIMTIME         0
#define ECMAX_BANDWIDTH         1000
#define ECMAX_FFVEL             1000
#define ECMAX_KFFACC            0
#define ECMAX_KFFDEC            0

#define ECMAX_POSENCREV         1
#define ECMAX_POSENCQC          (ECMAX_POLEPAIRS*6)
#define ECMAX_POSFACT_Z         1
#define ECMAX_POSFACT_N         1
#define ECMAX_FEEDREV           1
#define ECMAX_FEEDDIST          60

// Protótipos das funções
long setupECMAX_BC_Hall_Vel(long axisNo);

long main(void)
{
    long startTime;
    long currentTime;
    long rawVel1, rawVel2;
    long rpm1, rpm2;

    ErrorClear();

    // Definição de origens
    DefOrigin(AXIS1_NO);
    DefOrigin(AXIS2_NO);

    Delay(500);
    setupECMAX_BC_Hall_Vel(AXIS1_NO);
    Delay(500);
    Acc(AXIS1_NO, ECMAX_VELRES);
    Dec(AXIS1_NO, ECMAX_VELRES);

    Delay(500);
    setupECMAX_BC_Hall_Vel(AXIS2_NO);
    Delay(500);
    Acc(AXIS2_NO, ECMAX_VELRES);
    Dec(AXIS2_NO, ECMAX_VELRES);

    AxisControl(AXIS1_NO, ON);
    AxisControl(AXIS2_NO, ON);

    // Fase 1: Aceleração inicial
    Cvel(AXIS1_NO, 3000);
    Cvel(AXIS2_NO, 3000);
    AxisCvelStart(AXIS1_NO);
    AxisCvelStart(AXIS2_NO);
    print("Iniciando aceleracao para a frente...");
    Delay(8000);

    // Fase 2: Curva (motor 2 desacelera)
    Cvel(AXIS2_NO, 2000);
    print("Iniciando a curva...");
    Delay(5000);

    // Fase 3: Volta para aceleração igual
    Cvel(AXIS1_NO, 4000);
    Cvel(AXIS2_NO, 4000);
    AxisCvelStart(AXIS1_NO);
    AxisCvelStart(AXIS2_NO);
    print("Voltando à velocidade igual...");
	/*
    // Monitoramento de velocidade por 10 segundos
    startTime = Time();
    while ((Time() - startTime) < 10000)
    {
        currentTime = Time();
        // A cada 500 ms
        if ((currentTime - startTime) % 500 < 10)
        {
            rawVel1 = Avel(AXIS1_NO);
            rawVel2 = Avel(AXIS2_NO);

            rpm1 = (rawVel1 * 5) / 2;
            rpm2 = (rawVel2 * 5) / 2;

            print("Motor 1 Vel (RPM): ", rpm1);
            print("Motor 2 Vel (RPM): ", rpm2);
            print("-----");
        }

        Delay(5);
    }

    print("Encerrando programa.");
    return 0;
}*/

 while (1)
    {
        if (Time() % 500 == 0)
        {
            long rawVel1 = Avel(AXIS1_NO);
            long rawVel2 = Avel(AXIS2_NO);

            // Converte velocidade bruta para RPM usando fator 2.5 = (5/2)
            long rpm1 = (rawVel1 * 5) / 2;
            long rpm2 = (rawVel2 * 5) / 2;

            print("Motor 1 Vel (RPM): ", rpm1);
            print("Motor 2 Vel (RPM): ", rpm2);
            print("-----");

            Delay(5);
        }
    }

    return 0;
}


// Função de setup do motor
long setupECMAX_BC_Hall_Vel(long axisNo)
{
    sdkSetupHallEncoder(axisNo, HALL_ALIGNMENT_120DEGREE, ECMAX_HALL_DIRECT);
    HWAMP_PARAM(axisNo, HWAMP_COMMTYPE) = HWAMP_COMMTYPE_BLDC;
    HWAMP_PARAM(axisNo, HWAMP_MODE) = ECMAX_CONTROLMODE;
    HWAMP_PARAM(axisNo, HWAMP_POLES) = ECMAX_POLEPAIRS;
    HWAMP_PARAM(axisNo, HWAMP_MAXCUR) = ECMAX_MAXCUR;
    HWAMP_PARAM(axisNo, HWAMP_MAXRPM) = ECMAX_MAX_RPM;
    HWAMP_PARAM(axisNo, HWAMP_ENCRES) = ECMAX_POSENCQC;
    HWHALL_PARAM(axisNo, HWHALL_MODE) = HWHALL_MODE_ENABLE_VEL;
    HWAMP_PARAM(axisNo, HWAMP_PISRC_ACTVEL) = HWHALL_PROCESS_SRCINDEX(axisNo, PO_HWHALL_VEL);
    HWAMP_PARAM(axisNo, HWAMP_POSDIR) = -1;
    AXE_PROCESS(axisNo, REG_VELSMPT) = 100;
    sdkSetupCurrentPIControl(axisNo, 400, 80, 6000);
    sdkSetupVelocityPIControl(axisNo, 3000, 300, 6000);
    sdkSetupAxisMovementParam(axisNo, ECMAX_VELRES, ECMAX_MAX_RPM, ECMAX_RAMPTYPE, ECMAX_RAMPMIN, ECMAX_JERKMIN, ECMAX_POSERR);
    sdkSetupAxisDirection(axisNo, ECMAX_DIRECTION);
    sdkSetupPositionPIDControlExt(axisNo,
        ECMAX_KPROP,
        ECMAX_KINT,
        ECMAX_KDER,
        ECMAX_KILIM,
        ECMAX_KILIMTIME,
        ECMAX_BANDWIDTH,
        ECMAX_FFVEL,
        ECMAX_KFFACC,
        ECMAX_KFFDEC);
    sdkSetupAxisUserUnits(axisNo,
        ECMAX_POSENCREV,
        ECMAX_POSENCQC,
        ECMAX_POSFACT_Z,
        ECMAX_POSFACT_N,
        ECMAX_FEEDREV,
        ECMAX_FEEDDIST);
    sdkSetupVirtualI2T(axisNo, ECMAX_CONTCUR, ECMAX_THERMAL_TIME);

    return 1;
}
