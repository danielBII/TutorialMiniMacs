#include <SysDef.mh>
#include "..\..\..\..\..\..\SDK\SDK_ApossC.mc"

// Definição dos eixos para os dois motores
#define AXIS1_NO 0  // Eixo do primeiro motor
#define AXIS2_NO 1  // Eixo do segundo motor

// Configurações do motor (valores do datasheet)
#define ECMAX_CONTROLMODE	HWAMP_MODE_POS_VEL_CUR			// Modo de controle: posição, velocidade e corrente
#define ECMAX_HALL_ALIGNMENT	HALL_ALIGNMENT_120DEGREE   		// Alinhamento do sensor Hall (120 graus)
#define ECMAX_HALL_DIRECT	-1								// Direção do sinal do sensor Hall
#define ECMAX_POLEPAIRS		1								// Número de pares de polos do motor
#define ECMAX_CONTCUR		4720							// Corrente contínua nominal (mA)
#define ECMAX_MAXCUR	    6000							// Corrente máxima permitida (mA)
#define ECMAX_THERMAL_TIME	2760							// Constante térmica do enrolamento (ms)
#define ECMAX_MAX_RPM		8000							// Velocidade máxima (RPM)
#define ECMAX_VELRES		ECMAX_MAX_RPM					// Resolução de velocidade

#define ECMAX_RAMPTYPE		RAMPTYPE_JERKLIMITED			// Tipo de rampa (limitada por jerk)
#define ECMAX_RAMPMIN		100								// Aceleração máxima
#define ECMAX_JERKMIN		100								// Tempo mínimo para atingir aceleração máxima (ms)
#define ECMAX_POSERR		0								// Erro de posição permitido (0 desativa)

#define ECMAX_DIRECTION		-1								// Direção do motor
#define ECMAX_KPROP			0								// Ganho proporcional do PID posição
#define ECMAX_KINT			0								// Ganho integral do PID posição
#define ECMAX_KDER			0								// Ganho derivativo do PID posição
#define ECMAX_KILIM			1000							// Limite do termo integral posição
#define ECMAX_KILIMTIME		0								// Tempo de rampa para limite integral
#define ECMAX_BANDWIDTH		1000							// Banda de frequência para controlador posição
#define ECMAX_FFVEL			1000							// Termo feedforward de velocidade
#define ECMAX_KFFACC		0								// Termo feedforward de aceleração
#define ECMAX_KFFDEC		0								// Termo feedforward de desaceleração

#define ECMAX_POSENCREV		1								// Número de revoluções do encoder
#define ECMAX_POSENCQC		(ECMAX_POLEPAIRS*6)			// Contagem por revolução do encoder (quadcounts)
#define ECMAX_POSFACT_Z		1								// Fator de posição eixo de entrada
#define ECMAX_POSFACT_N		1								// Fator de posição eixo de saída
#define ECMAX_FEEDREV		1								// Revoluções do eixo da engrenagem
#define ECMAX_FEEDDIST		60								// Distância por revolução (para conversão rpm)


// Protótipos das funções
long setupECMAX_BC_Hall_Vel(long axisNo);

long main(void)
{
	ErrorClear();  // Limpa erros anteriores

	// Define a origem para os dois eixos
	DefOrigin(AXIS1_NO);
	DefOrigin(AXIS2_NO);

	// Configuração do motor 1
	Delay(500);
	setupECMAX_BC_Hall_Vel(AXIS1_NO);
	Delay(500);
	Acc(AXIS1_NO, ECMAX_VELRES);  // Define aceleração máxima para motor 1
	Dec(AXIS1_NO, ECMAX_VELRES);  // Define desaceleração máxima para motor 1

	// Configuração do motor 2
	Delay(500);
	setupECMAX_BC_Hall_Vel(AXIS2_NO);
	Delay(500);
	Acc(AXIS2_NO, ECMAX_VELRES);  // Define aceleração máxima para motor 2
	Dec(AXIS2_NO, ECMAX_VELRES);  // Define desaceleração máxima para motor 2

	// Liga motor 1
	Cvel(AXIS1_NO, ECMAX_MAX_RPM);    // Define velocidade desejada para motor 1
	AxisControl(AXIS1_NO, ON);        // Habilita controlador do motor 1
	AxisCvelStart(AXIS1_NO);          // Inicia a rampa de velocidade do motor 1



	//Delay(8000);




	// Liga motor 2
	Cvel(AXIS2_NO, ECMAX_MAX_RPM	);    // Define velocidade desejada para motor 2
	AxisControl(AXIS2_NO, ON);        // Habilita controlador do motor 2
	AxisCvelStart(AXIS2_NO);          // Inicia a rampa de velocidade do motor 2

	print("Start axis 1 and 2");      // Mensagem indicando início do controle dos dois motores

	// Loop principal de monitoramento
	while(1)
	{
		if(Time()%500==0)  // A cada 500 ms imprime velocidade dos dois motores
		{
			print("Motor 1 velocity (RPM): ", Avel(AXIS1_NO));
			print("Motor 2 velocity (RPM): ", Avel(AXIS2_NO));
			print("-----");
			Delay(5);
		}
	}

	// Código para parar motores (se desejar usar)
	AxisCvelStop(AXIS1_NO);
	AxisCvelStop(AXIS2_NO);

	while(AxisMoving(AXIS1_NO) || AxisMoving(AXIS2_NO));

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

	// Configuração do controlador PI de corrente
	sdkSetupCurrentPIControl(axisNo,
	                         400,     // Ganho proporcional (Kp)
	                         80,      // Ganho integral (Ki)
	                         6000);   // Limite integral (KiLim)

	// Configuração do controlador PI de velocidade
	sdkSetupVelocityPIControl(axisNo,
	                           3000,   // Ganho proporcional (Kp)
	                           300,    // Ganho integral (Ki)
	                           6000);  // Limite integral (KiLim)

	// Parâmetros de movimento do eixo
	sdkSetupAxisMovementParam(axisNo,
	                           ECMAX_VELRES,
	                           ECMAX_MAX_RPM,
	                           ECMAX_RAMPTYPE,
	                           ECMAX_RAMPMIN,
	                           ECMAX_JERKMIN,
	                           ECMAX_POSERR);

	// Configuração da direção do eixo
	sdkSetupAxisDirection(axisNo, ECMAX_DIRECTION);

	// Configuração PID do controlador de posição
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

	// Configuração das unidades de usuário (posição, velocidade)
	sdkSetupAxisUserUnits(axisNo,
	                       ECMAX_POSENCREV,
	                       ECMAX_POSENCQC,
	                       ECMAX_POSFACT_Z,
	                       ECMAX_POSFACT_N,
	                       ECMAX_FEEDREV,
	                       ECMAX_FEEDDIST);

	// Configuração do sistema de proteção térmica
	sdkSetupVirtualI2T(axisNo, ECMAX_CONTCUR, ECMAX_THERMAL_TIME);

	return 1;
}
