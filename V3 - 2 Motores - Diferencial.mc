#include "..\..\..\..\..\..\SDK\SDK_ApossC.mc"

// Definição dos eixos para os dois motores
#define AXIS1_NO 0
#define AXIS2_NO 1

// Configurações do motor (valores do datasheet)
#define ECMAX_CONTROLMODE	HWAMP_MODE_POS_VEL_CUR
#define ECMAX_HALL_ALIGNMENT	HALL_ALIGNMENT_120DEGREE
#define ECMAX_HALL_DIRECT	-1
#define ECMAX_POLEPAIRS		1
#define ECMAX_CONTCUR		4720
#define ECMAX_MAXCUR	    6000
#define ECMAX_THERMAL_TIME	2760
#define ECMAX_MAX_RPM		8000
#define ECMAX_VELRES		ECMAX_MAX_RPM

#define ECMAX_RAMPTYPE		RAMPTYPE_JERKLIMITED
#define ECMAX_RAMPMIN		100
#define ECMAX_JERKMIN		100
#define ECMAX_POSERR		0

#define ECMAX_DIRECTION		-1
#define ECMAX_KPROP			0
#define ECMAX_KINT			0
#define ECMAX_KDER			0
#define ECMAX_KILIM			1000
#define ECMAX_KILIMTIME		0
#define ECMAX_BANDWIDTH		1000
#define ECMAX_FFVEL			1000
#define ECMAX_KFFACC		0
#define ECMAX_KFFDEC		0

#define ECMAX_POSENCREV		1
#define ECMAX_POSENCQC		(ECMAX_POLEPAIRS*6)
#define ECMAX_POSFACT_Z		1
#define ECMAX_POSFACT_N		1
#define ECMAX_FEEDREV		1
#define ECMAX_FEEDDIST		60

// Controle da rampa
#define MIN_SPEED 1000
#define MAX_SPEED 8000
#define STEP_RAMP 500
#define DELAY_RAMP 200

// Parâmetros de detecção de travamento
#define STALL_VEL_THRESHOLD  100
#define STALL_POS_DELTA_MIN  5
#define STALL_CHECK_INTERVAL 1000

// Protótipos das funções
long setupECMAX_BC_Hall_Vel(long axisNo);

long main(void)
{
	long vel1, vel2;
	long lastPos1 = 0, lastPos2 = 0;
	long lastCheckTime = 0;
	long currentTime = 0;

	ErrorClear();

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

	vel1 = MIN_SPEED;
	vel2 = MIN_SPEED;

	// Aceleração gradual independente
	while (vel1 <= MAX_SPEED || vel2 <= MAX_SPEED)
	{
		if (vel1 <= MAX_SPEED)
		{
			Cvel(AXIS1_NO, vel1);
			AxisCvelStart(AXIS1_NO);
			vel1 += STEP_RAMP;
		}

		if (vel2 <= MAX_SPEED)
		{
			Cvel(AXIS2_NO, vel2);
			AxisCvelStart(AXIS2_NO);
			vel2 += STEP_RAMP;
		}

		print("Motor 1 RPM: ", (vel1 <= MAX_SPEED) ? vel1 : MAX_SPEED);
		print("Motor 2 RPM: ", (vel2 <= MAX_SPEED) ? vel2 : MAX_SPEED);
		Delay(DELAY_RAMP);
	}

	Delay(3000);

	// Desaceleração gradual independente
	while (vel1 >= MIN_SPEED || vel2 >= MIN_SPEED)
	{
		if (vel1 >= MIN_SPEED)
		{
			Cvel(AXIS1_NO, vel1);
			AxisCvelStart(AXIS1_NO);
			vel1 -= STEP_RAMP;
		}

		if (vel2 >= MIN_SPEED)
		{
			Cvel(AXIS2_NO, vel2);
			AxisCvelStart(AXIS2_NO);
			vel2 -= STEP_RAMP;
		}

		print("Motor 1 RPM: ", (vel1 >= MIN_SPEED) ? vel1 : MIN_SPEED);
		print("Motor 2 RPM: ", (vel2 >= MIN_SPEED) ? vel2 : MIN_SPEED);
		Delay(DELAY_RAMP);
	}

	// Inicialização dos valores para detecção de travamento
	lastPos1 = Apos(AXIS1_NO);
	lastPos2 = Apos(AXIS2_NO);
	lastCheckTime = Time();

	while(1)
	{
		currentTime = Time();

		// A cada 500 ms imprime velocidade e posição
		if(currentTime % 500 == 0)
		{
			long vel1_curr = Avel(AXIS1_NO);
			long pos1_curr = Apos(AXIS1_NO);

			long vel2_curr = Avel(AXIS2_NO);
			long pos2_curr = Apos(AXIS2_NO);

			print("Motor 1 Vel (RPM): ", vel1_curr);
			print("Motor 1 Pos: ", pos1_curr);
			print("Motor 2 Vel (RPM): ", vel2_curr);
			print("Motor 2 Pos: ", pos2_curr);
			print("-----");
			Delay(5);
		}

		// Checagem de travamento a cada STALL_CHECK_INTERVAL
		if(currentTime - lastCheckTime >= STALL_CHECK_INTERVAL)
		{
			long vel1_curr = Avel(AXIS1_NO);
			long pos1_curr = Apos(AXIS1_NO);
			long vel2_curr = Avel(AXIS2_NO);
			long pos2_curr = Apos(AXIS2_NO);

			if(vel1_curr > STALL_VEL_THRESHOLD && (pos1_curr - lastPos1 < STALL_POS_DELTA_MIN && lastPos1 - pos1_curr < STALL_POS_DELTA_MIN))
			{
				print("ATENCAO: Motor 1 pode estar travado!");
				// AxisCvelStop(AXIS1_NO); // Descomente para parar motor ao detectar travamento
			}

			if(vel2_curr > STALL_VEL_THRESHOLD && (pos2_curr - lastPos2 < STALL_POS_DELTA_MIN && lastPos2 - pos2_curr < STALL_POS_DELTA_MIN))
			{
				print("ATENCAO: Motor 2 pode estar travado!");
				// AxisCvelStop(AXIS2_NO); // Descomente para parar motor ao detectar travamento
			}

			lastPos1 = pos1_curr;
			lastPos2 = pos2_curr;
			lastCheckTime = currentTime;
		}
	}

	AxisCvelStop(AXIS1_NO);
	AxisCvelStop(AXIS2_NO);

	while (AxisMoving(AXIS1_NO) || AxisMoving(AXIS2_NO));

	print("Finished");

	return 0;
}

// Função que configura os parâmetros do motor BLDC usando sensor Hall
long setupECMAX_BC_Hall_Vel(long axisNo)
{
	sdkSetupHallEncoder(axisNo, HALL_ALIGNMENT_120DEGREE, ECMAX_HALL_DIRECT);

	HWAMP_PARAM(axisNo, HWAMP_COMMTYPE) = HWAMP_COMMTYPE_BLDC;
	HWAMP_PARAM(axisNo, HWAMP_MODE)     = ECMAX_CONTROLMODE;
	HWAMP_PARAM(axisNo, HWAMP_POLES)    = ECMAX_POLEPAIRS;
	HWAMP_PARAM(axisNo, HWAMP_MAXCUR)   = ECMAX_MAXCUR;
	HWAMP_PARAM(axisNo, HWAMP_MAXRPM)   = ECMAX_MAX_RPM;
	HWAMP_PARAM(axisNo, HWAMP_ENCRES)   = ECMAX_POSENCQC;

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
