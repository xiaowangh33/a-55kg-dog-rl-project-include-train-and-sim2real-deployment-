
#include "state_machine.hpp"


#include "quardLeg_defines.h"
#include "robo_core.h"
#include "robo_rpc.h"


using namespace ROBO_CORE;

#ifdef BUILD_SIMULATION
    #define BACKWARD_HAS_DW 1
    #include "backward.hpp"
    namespace backward{
        backward::SignalHandling sh;
    }
#endif
using namespace types;

MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();

json handler_func_cmd(const json &args, const json &kwargs)
{
	std::pair<int, json> result;
	bool ret = get_args_cmd_pre_run(args, kwargs, result);
	if (!ret)
	{
		throw std::runtime_error("CtrlCmdRpc: invalid arguments");
	}
	int cmd = result.first;
	json cmd_data = result.second;

	return json{{"CtrlCmd", cmd}};
};


int main(int argc, char **argv){
    

    /*初始化内核*/
	if (argc >= 4)
	{
		ROBO_CORE::init_core_client(argv[1], argv[2], argv[3], handler_func_cmd);
	}
	else
	{
		throw std::runtime_error("main ctrl must be started by robo_core_main with 3 arguments");
	}


		/*初始化共享内存*/
	sbf_soem_motor = ROBO_CORE::open_sharemem_yaml("${PROGRAM_ROOT_PATH}/Sources/SOEM_data_shm.yaml");
	sbf_robot_state = ROBO_CORE::open_sharemem_yaml("${PROGRAM_ROOT_PATH}/Sources/robot_state_shm.yaml");
	robot_data_all = (ShmRobotDataAll *)sbf_robot_state->pdata;
	init_RobotDataAll();

	StateMachine state_machine(RobotType::Mydog);



    state_machine.Run();



	ROBO_CORE::end_core();

    return 0;
}