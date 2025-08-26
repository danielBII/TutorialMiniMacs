 /** funcinal
*	@brief		This program shows the control of a BLDC motor without encoder
*	@detail		This example shows the setup of an ECMAX  motor without encoder block commutated.\n
*				The Hall signal is used for velocity control.
*				For this purpose the following must be configured: \n
*				- Hall \n
*				- Amplifier \n
*				- ControllerMode and controller (velocity, current) \n
*				- Axis parameters (user units, direction, limits) \n
*
*				It is recommended to implement the setup of a motor outside the main program in an external *.mh file.
*
*	$Revision: 271 $
*
*/
// inclusão das bibliotecas necessárias para configuração do programa
#include <SysDef.mh>
#include "..\..\..\..\..\..\SDK\SDK_ApossC.mc"

//Define o número do eixo que será controlado.
#define AXIS1_NO				0	                         // Define o eixo em que deve ser conectado X10=0, X20=1, X30=2 e X40=3

// configuração do motor (valores retirados do datasheet)
#define ECMAX_CONTROLMODE	HWAMP_MODE_POS_VEL_CUR			//Tipo de controle (controle de velocidade)
#define ECMAX_HALL_ALIGNMENT	HALL_ALIGNMENT_120DEGREE   //Alinhamento do sensor hall (120º)
#define ECMAX_HALL_DIRECT	-1							  //Direção do sentido do sensor hall
#define ECMAX_POLEPAIRS		1							 //Número de pares polos do motor
#define ECMAX_CONTCUR		4720						//Corrente contínua nominal permitida em mA
#define ECMAX_MAXCUR	    6000					   //Corrente máxima permitida mA
#define ECMAX_THERMAL_TIME	2760					  //Constante de tempo térmica do enrolamento

//configuração da velocidade
#define ECMAX_MAX_RPM		8000 					//Velocidade máxima em RPM
#define ECMAX_VELRES		ECMAX_MAX_RPM          //Resolução de velocidade

//Controlador de Corrente
#define ECMAX_CURKPROP		400					//Fator proporcional do controlador de corrente (Kp)
#define ECMAX_CURKINT		80				   //Fator integral do controlador de corrente (Ki)
#define ECMAX_CURKILIM		6000			  //Limite integral do controlador de corrente em mA

//Controlador de Velocidade
#define ECMAX_VELKPROP		900			//Fator proporcional do controlador de velocidade (Kp)
#define ECMAX_VELKINT		80			   //Fator integral do controlador de velocidade (Ki)
#define ECMAX_VELKILIM		1500		  //Limite integral do controlador de velocidade em mA


//Sem um sinal de encoder, movimentos lentos devem ser evitados. Portanto, é aconselhável não fazer uma corrida com limitação de solavancos..
#define ECMAX_RAMPTYPE	RAMPTYPE_JERKLIMITED	//Tipo de rampa (trapezoidal)
#define ECMAX_RAMPMIN	100			   //Aceleração máxima
#define ECMAX_JERKMIN	100			  //Tempo mínimo para atingir aceleração máxima em ms
#define ECMAX_POSERR	0            //Erro de posição máximo permitido (0 --> desabilitado)


//Configura a direção do motor e desabilita o controlador de posição
#define ECMAX_DIRECTION	-1		         //Orientação das unidades de usuário
#define	ECMAX_KPROP		0		        //Valor proporcional para controle de posição
#define	ECMAX_KINT		0		       //Valor integral para controle de posição
#define	ECMAX_KDER		0			  //Valor derivativo para controle de posição

//Controlador de posição e do sistema de alimentação direta
#define	ECMAX_KILIM		1000		//Limita o valor máximo que o termo integral do controlador de posição pode atingir
#define	ECMAX_KILIMTIME	0		   //Define um tempo de rampa para o limite integral
#define	ECMAX_BANDWIDTH	1000	  //Define a faixa de frequência em que o controlador de posição está ativo
#define	ECMAX_FFVEL		1000     //Adiciona um termo de alimentação direta proporcional à velocidade de referência, melhorando a resposta dinâmica.
#define	ECMAX_KFFACC	0	    //Adiciona um termo proporcional à aceleração de referência, compensando inércia
#define	ECMAX_KFFDEC	0	   //Adiciona um termo proporcional à desacelaração de referência, compensando inércia

//Configura como as posições e velocidades são interpretadas pelo sistema
#define	ECMAX_POSENCREV	1						//Número de revoluções do motor
#define	ECMAX_POSENCQC	(ECMAX_POLEPAIRS*6)	   //Quadcounts por revolução
#define	ECMAX_POSFACT_Z	1					  //Revoluções do eixo de entrada
#define	ECMAX_POSFACT_N	1					 //Revoluções do eixo de saída
#define	ECMAX_FEEDREV	1					//Revoluções do eixo de saída da caixa de engrenagens
#define	ECMAX_FEEDDIST	60				   //Distância por revolução (converte rps para rpm)

//Declaração da função de configuração do sensor Hall
long setupECMAX_BC_Hall_Vel(long axisNo);

//Função Principal
long main(void)
{
	long startTime;           //Variável para armazenar tempo inicial (não utilizada neste código)
	ErrorClear();            //Limpa quaisquer erros anteriores do sistema
	DefOrigin(AXIS1_NO);    //Define a origem do eixo 0 (AXIS1_NO = 0)


	//Configura o eixo e amplificador (Hall, controladores, limites etc.)
	Delay(500);
	setupECMAX_BC_Hall_Vel(AXIS1_NO);

	//Como não há encoder, a aceleração deve ser a máxima possível para evitar problemas em baixas velocidades.
	Delay(500);
	Acc(AXIS1_NO, ECMAX_VELRES);    //Define aceleração máxima (em RPM/s)
	Dec(AXIS1_NO, ECMAX_VELRES);   //Define desaceleração máxima (igual à aceleração)

	//Define a velocidade desejada em RPM (ECMAX_MAX_RPM = 8000 RPM)
	Delay(1000);
	Cvel(AXIS1_NO, ECMAX_MAX_RPM);
 	AxisControl(AXIS1_NO, ON);    //Liga o eixo (habilita o controlador)
	print("Start axis");         //Mensagem de debug (início do movimento)
	AxisCvelStart(AXIS1_NO);	//Inicia a rampa de velocidade
    Delay(100);
	while(1) //loop infinito
	{
	    // A cada 500 ms, imprime a velocidade atual
		if(Time()%500==0)
			{
				print("Actual velocity (RPM): ", Avel(AXIS1_NO));
				print("Target velocity (RPM): ", HWAMP_PARAM(AXIS1_NO, 45));      // SETVEL
				print("Measured current (mA): ", HWAMP_PARAM(AXIS1_NO, 91));      // Medição real de corrente
				print("Error Status: ", HWAMP_PARAM(AXIS1_NO, 94));               // ERRSTAT
				print("-----");
				Delay(5);
			}

		/* // Trecho para limitar o loop em 10 segundos
		if(Avel(AXIS1_NO)>=ECMAX_MAX_RPM)
		{
			print("Actual velocity: ",Avel(AXIS1_NO));
			print("Max RPM is reached");
			print("Stop cmd after 10000 ms Delay");
			Delay(10000);
			break;
		}
		*/
	}

	AxisCvelStop(AXIS1_NO);		      //Interrompe a rampa de velocidade
	print("Stop axis");              //Mensagem de debug
	while(AxisMoving(AXIS1_NO));    //Aguarda o motor parar completamente
	print("Finished");             //Confirmação de conclusão

    return(0);                   //Fim do programa
}



//Função para configurar todos os parâmetros necessários para o controle de um motor BLDC usando sinais Hall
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

	// ⬆️ Corrente: aumentamos o limite para permitir torque total
	sdkSetupCurrentPIControl(axisNo,
	                         400,     // Kp
	                         80,      // Ki
	                         6000);   // KiLim

	// ⬆️ Controle de velocidade mais agressivo
	sdkSetupVelocityPIControl(axisNo,
	                           3000,   // Kp
	                           300,    // Ki
	                           6000);  // KiLim

	sdkSetupAxisMovementParam(axisNo,
	                           ECMAX_VELRES,
	                           ECMAX_MAX_RPM,
	                           ECMAX_RAMPTYPE,
	                           ECMAX_RAMPMIN,
	                           ECMAX_JERKMIN,
	                           ECMAX_POSERR);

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