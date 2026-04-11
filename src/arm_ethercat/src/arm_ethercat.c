#define AnaInSlavePos 8192, 0
#define ZeroErr 0x5a65726f, 0x00029252
#define frequency 1000
#define MY_STACK_SIZE 8192

#include <limits.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <arm_ethercat/arm_ethercat.h>
#include <sys/resource.h>
#include <sys/time.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>

// Application parameters
#define FREQUENCY 1000
#define CLOCK_TO_USE CLOCK_MONOTONIC
#define MEASURE_TIMING

#define NSEC_PER_SEC (1000000000L)
#define PERIOD_NS (NSEC_PER_SEC / FREQUENCY) /*本次设置周期PERIOD_NS为1ms*/

#define DIFF_NS(A, B) \
    (((B).tv_sec - (A).tv_sec) * NSEC_PER_SEC + (B).tv_nsec - (A).tv_nsec)

#define TIMESPEC2NS(T) ((uint64_t)(T).tv_sec * NSEC_PER_SEC + (T).tv_nsec)

static unsigned int counter = 0;
static unsigned int blink = 0;
static unsigned int sync_ref_counter = 0;
const struct timespec cycletime = {0, PERIOD_NS};
int eth_enc_offset_[NSLAVE] = {0}, eth_digital_input[4] = {0, 0, 0, 0};

int16_t status[NSLAVE] = {0};

/*****************************************************************************/

// 两个时间相加
struct timespec timespec_add(struct timespec time1, struct timespec time2)
{
    struct timespec result;

    if ((time1.tv_nsec + time2.tv_nsec) >= NSEC_PER_SEC)
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec + 1;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec - NSEC_PER_SEC;
    }
    else
    {
        result.tv_sec = time1.tv_sec + time2.tv_sec;
        result.tv_nsec = time1.tv_nsec + time2.tv_nsec;
    }

    return result;
}

void check_domain_state(void)
{
    ec_domain_state_t ds = {};
    ec_domain_state_t ds1 = {};
    // domainServoInput
    ecrt_domain_state(domainServoInput, &ds);
    if (ds.working_counter != domainServoInput_state.working_counter)
    {
        // printf("domainServoInput: WC %u.\n", ds.working_counter);
    }
    if (ds.wc_state != domainServoInput_state.wc_state)
    {
        // printf("domainServoInput: State %u.\n", ds.wc_state);
    }
    domainServoInput_state = ds;
    // domainServoOutput
    ecrt_domain_state(domainServoOutput, &ds1);
    if (ds1.working_counter != domainServoOutput_state.working_counter)
    {
        // printf("domainServoOutput: WC %u.\n", ds1.working_counter);
    }
    if (ds1.wc_state != domainServoOutput_state.wc_state)
    {
        // printf("domainServoOutput: State %u.\n", ds1.wc_state);
    }
    domainServoOutput_state = ds1;
}
// 发送消息的频率设置

/****************************************************************************/

void check_master_state()
{
    ec_master_state_t ms;

    ecrt_master_state(master, &ms);

    if (ms.slaves_responding != master_state.slaves_responding)
        printf("%u slave(s).\n", ms.slaves_responding);
    if (ms.al_states != master_state.al_states)
        printf("AL states: 0x%02X.\n", ms.al_states);
    if (ms.link_up != master_state.link_up)
        printf("Link is %s.\n", ms.link_up ? "up" : "down");
    master_state = ms;
}

static void do_rt_task(struct timespec time)
{
    ecrt_master_receive(master);
    ecrt_domain_process(domainServoOutput);
    ecrt_domain_process(domainServoInput);
    check_domain_state();
    // int16_t raw_value = EC_READ_S16(domainInput_pd + offset[0].status_word);

    static int task_num = 0;
    task_num++;

    if (!(task_num % 500))
    {
        check_master_state();

        // printf("Status word:%x", raw_value);
    }
    for (int j = 0; j < NSLAVE; j++)
    {
	int i;
	if(j == 0)
	  i = 2;
	else if(j == 2)
	  i = 0;
	else
	  i = j;
	status[2] = EC_READ_S16(domainInput_pd + offset[2].status_word);
	if((status[2]  & 0x006f) != 0x0027)
	 i = 2;

        status[i] = EC_READ_S16(domainInput_pd + offset[i].status_word);
        if (status[i] == 0x0208)
        {
            EC_WRITE_U16(domainOutput_pd + offset[i].ctrl_word, 0x80); // 错误复位

            EC_WRITE_S8(domainOutput_pd + offset[i].operation_mode, 8);
        }
        else if ((status[i] & 0x004f) == 0x0040)
        {

            EC_WRITE_S32(domainOutput_pd + offset[i].target_Pose, EC_READ_S32(domainInput_pd + offset[i].current_position));
            EC_WRITE_U16(domainOutput_pd + offset[i].ctrl_word, 0x0006);
        }
        else if ((status[i] & 0x006f) == 0x0021)
        {
            EC_WRITE_U16(domainOutput_pd + offset[i].ctrl_word, 0x0007); // 0x000f
        }
        else if ((status[i] & 0x006f) == 0x0023)
        {
            EC_WRITE_U16(domainOutput_pd + offset[i].ctrl_word, 0x000f);
        }
        else if ((status[0] & 0x006f) == 0x0027 & (status[1] & 0x006f) == 0x0027 & (status[2]  & 0x006f) == 0x0027& (status[3] & 0x006f) == 0x0027 & (status[4] & 0x006f) == 0x0027 & (status[5] & 0x006f) == 0x0027)
        {
            loop_flag = 1;
            eth_curr_pos_[i] = EC_READ_S32(domainInput_pd + offset[i].current_position); // 读取当前位置
                                                                                         // printf("slave: position 0x%04X.\n", EC_READ_U16(domainInput_pd + offset[0].current_position));
            printf("position %d: %d\n", i, (eth_curr_pos_[i]));
            // printf("position: %f\n", ( eth_curr_pos_[0] * 0.0027458));
            // int target_position = actual_position  - 100;
            eth_tar_pos_[i] = eth_home_pos_[i] + eth_enc_offset_[i];
            printf("eth_tar_pos_[%d] = %d\n", i, eth_tar_pos_[i]);
            printf("eth_enc_offset_[%d] = %d\n", i, eth_enc_offset_[i]);
            printf("eth_home_pos_[%d] = %d\n", i, eth_home_pos_[i]);
            if (abs(abs(EC_READ_S32(domainInput_pd + offset[i].current_position)) - abs(eth_tar_pos_[i])) > 100000)
            {
                printf("-----------------Erro------------------\n");
                EC_WRITE_S32(domainOutput_pd + offset[i].target_Pose, EC_READ_S32(domainInput_pd + offset[i].current_position));
            }
            else
            {
                EC_WRITE_S32(domainOutput_pd + offset[i].target_Pose, eth_tar_pos_[i]);
            }
        }
        else if ((status[i] & 0x006f) == 0x0027)
        {
            EC_WRITE_S32(domainOutput_pd + offset[i].target_Pose, EC_READ_S32(domainInput_pd + offset[i].current_position));
        }
         else if ((status[i]  & 0x0008) == 0x0008)
        {
            EC_WRITE_U16(domainOutput_pd + offset[i].ctrl_word, 0x0080); // 错误复位
        }
        printf("slave %d: status  0x%04X.\n", i, (status[i] & 0x006f));
    }
    //eth_curr_pos_[2] = eth_home_pos_[2];

    ecrt_domain_queue(domainServoOutput);
    ecrt_domain_queue(domainServoInput);
    clock_gettime(CLOCK_TO_USE, &time);
    ecrt_master_sync_reference_clock_to(master, TIMESPEC2NS(time));
    ecrt_master_sync_slave_clocks(master);

    ecrt_master_send(master);
}

void *simple_cyclic_task(void *data)
{
    printf("cyclic_task\n");
    struct timespec wakeupTime, time;
#ifdef MEASURE_TIMING
    struct timespec startTime, endTime, lastStartTime = {};
    uint32_t period_ns = 0, exec_ns = 0, latency_ns = 0, latency_min_ns = 0,
             latency_max_ns = 0, period_min_ns = 0, period_max_ns = 0,
             exec_min_ns = 0, exec_max_ns = 0;
#endif
    clock_gettime(CLOCK_TO_USE, &wakeupTime);
    while (1)
    {
        wakeupTime = timespec_add(wakeupTime, cycletime);
        clock_nanosleep(CLOCK_TO_USE, TIMER_ABSTIME, &wakeupTime, NULL);
        ecrt_master_application_time(master, TIMESPEC2NS(wakeupTime));

#ifdef MEASURE_TIMING
        clock_gettime(CLOCK_TO_USE, &startTime);
        latency_ns = DIFF_NS(wakeupTime, startTime);
        period_ns = DIFF_NS(lastStartTime, startTime);
        exec_ns = DIFF_NS(lastStartTime, endTime);
        lastStartTime = startTime;

        if (latency_ns > latency_max_ns)
        {
            latency_max_ns = latency_ns;
        }
        if (latency_ns < latency_min_ns)
        {
            latency_min_ns = latency_ns;
        }
        if (period_ns > period_max_ns)
        {
            period_max_ns = period_ns;
        }
        if (period_ns < period_min_ns)
        {
            period_min_ns = period_ns;
        }
        if (exec_ns > exec_max_ns)
        {
            exec_max_ns = exec_ns;
        }
        if (exec_ns < exec_min_ns)
        {
            exec_min_ns = exec_ns;
        }
#endif

        do_rt_task(time);

#ifdef MEASURE_TIMING
        clock_gettime(CLOCK_TO_USE, &endTime);
#endif
    }
}

int init_ethercat()
{
    // 启动主站

    master = ecrt_request_master(0);
    if (!master)
    {
        return -1;
    }

    domainServoOutput = ecrt_master_create_domain(master);
    if (!domainServoOutput)
    {
        return -1;
    }
    domainServoInput = ecrt_master_create_domain(master);
    if (!domainServoInput)
    {
        return -1;
    }

    for (int j = 0; j < NSLAVE; j++)
    {
	int i;
	if(j == 0)
	  i = 2;
	else if(j == 2)
	  i = 0;
	else
	  i = j;

        if (!(sc[i] = ecrt_master_slave_config(master, 0, i, X3E_VID_PID)))
        {
            fprintf(stderr, "配置从站失败\n");
            return -1;
        }
        printf("配置PDO信息\n");
        if (ecrt_slave_config_pdos(sc[i], EC_END, slave_0_syncs))
        {
            fprintf(stderr, "对齐PDO信息失败\n");
            return -1;
        }
    }
    // 在domain中注册PDO条目
    if (ecrt_domain_reg_pdo_entry_list(domainServoOutput, domainServoOutput_regs))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        return -1;
    }
    if (ecrt_domain_reg_pdo_entry_list(domainServoInput, domainServoInput_regs))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        return -1;
    }
    for (int j = 0; j < NSLAVE; j++)
{
	int i;
	if(j == 0)
	  i = 2;
	else if(j == 2)
	  i = 0;
	else
	  i = j;
	//ecrt_slave_config_sdo16(sc[i], 0x1c32, 1, 2);
	//ecrt_slave_config_sdo16(sc[i], 0x1c33, 1, 2);
        ecrt_slave_config_dc(sc[i], 0x0300, PERIOD_NS*6,  4400000, 0, 0);
}
    // 激活master
    if (ecrt_master_activate(master))
    {
        return -1;
    }
    printf("激活master成功\n");
    /********************/
    if (!(domainInput_pd = ecrt_domain_data(domainServoInput)))
    {
        fprintf(stderr, "  Failed to get domain data pointer.\n");
        return -1;
    }
    if (!(domainOutput_pd = ecrt_domain_data(domainServoOutput)))
    {
        fprintf(stderr, "  Failed to get domain data pointer.\n");
        return -1;
    }

    return 0;
}

bool igh_configure()
{
    // 启动主站，启动线程
    struct sched_param param;
    pthread_attr_t attr;
    pthread_t thread;
    int ret;

    ret = init_ethercat();
    printf("主站启动成功");
    if (ret)
    {
        printf("Failed to init EtherCAT master.\n");
        exit(-2);
    }

    /* Lock memory */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        printf("mlockall() failed: %m\n");
        exit(-2);
    }

    /* Initialize pthread attributes (default values) */
    ret = pthread_attr_init(&attr);
    if (ret)
    {
        printf("init pthread attributes failed\n");
        goto out;
    }

    /* Set a specific stack size  */
    ret = pthread_attr_setstacksize(&attr, PTHREAD_STACK_MIN + MY_STACK_SIZE);
    if (ret)
    {
        printf("pthread setstacksize failed\n");
        goto out;
    }

    /* Set scheduler policy and priority of pthread */
    ret = pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    if (ret)
    {
        printf("pthread setschedpolicy failed\n");
        goto out;
    }

    param.sched_priority = 80;
    ret = pthread_attr_setschedparam(&attr, &param);
    if (ret)
    {
        printf("pthread setschedparam failed\n");
        goto out;
    }

    /* Use scheduling parameters of attr */
    ret = pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    if (ret)
    {
        printf("pthread setinheritsched failed\n");
        goto out;
    }

    /* Create a pthread with specified attributes */
    ret = pthread_create(&thread, &attr, simple_cyclic_task, NULL);
    if (ret)
    {
        printf("create pthread failed: %s\n", strerror(ret));
        goto out;
    }

    ret = pthread_setname_np(thread, "ethercat-rt");
    if (ret)
    {
        printf("failed to set thread name\n");
    }

    /* Join the thread and wait until it is done */
    // ret = pthread_join(thread, NULL);
    // if (ret)
    // {
    //     printf("join pthread failed: %m\n");
    // }

out:
    return ret;
}

void igh_stop()
{
    //	receive process data
    ecrt_master_receive(master);
    ecrt_domain_process(domainServoOutput);
    ecrt_domain_process(domainServoInput);
    //	send process data
    ecrt_domain_queue(domainServoOutput);
    ecrt_domain_queue(domainServoInput);
    ecrt_master_send(master);
}
void igh_cleanup()
{
    printf("End of Program\n");
    ecrt_release_master(master);
}

int *igh_get_curr_pos()
{
    return eth_curr_pos_;
}

int *igh_get_switch_state()
{
    return state_;
}

int *igh_update(int *offset_)
{

    for (int j = 0; j < NSLAVE; j++)
    {
        if (offset_[j] == -eth_home_pos_[j])
            eth_enc_offset_[j] = 0;
        else
            eth_enc_offset_[j] = offset_[j];
        //		printf("offset=%d\n",offset_[j]);
    }

    return eth_curr_pos_;
}

int *igh_read()
{
    return eth_curr_pos_;
}

void *igh_write(int *offset_)
{
    for (int j = 0; j < NSLAVE; j++)
    {
        if (offset_[j] == -eth_home_pos_[j])
            eth_enc_offset_[j] = 0;
        else
            eth_enc_offset_[j] = offset_[j];
        //		printf("offset=%d\n",offset_[j]);
    }
}

int *igh_get_home_pos()
{

    return eth_home_pos_;
}
