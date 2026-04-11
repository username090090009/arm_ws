#ifndef ARM_ETHERCAT
#define ARM_ETHERCAT

#include <stdbool.h>
#include "ecrt.h"


#define X3E_Pos1  0, 0
#define X3E_Pos2  0, 1
#define X3E_Pos3  0, 2
#define X3E_Pos4  0, 3
#define X3E_Pos5  0, 4
#define X3E_Pos6  0, 5
#define X3E_VID_PID 0x000116c7, 0x003e0402
#define NSLAVE 6
#define slave_num 6
// EtherCAT
static ec_slave_config_t *sc[NSLAVE] ;
static ec_master_t *master = NULL;
static ec_master_state_t master_state = {};

static ec_domain_t *domainServoInput = NULL;
static ec_domain_state_t domainServoInput_state = {};
static ec_domain_t *domainServoOutput = NULL;
static ec_domain_state_t domainServoOutput_state = {};

static uint8_t *domainOutput_pd = NULL;
static uint8_t *domainInput_pd = NULL;

static struct
{
  unsigned int operation_mode;
  unsigned int ctrl_word;
  unsigned int target_Pose;
  unsigned int probe_function;
  unsigned int error_code;
  unsigned int target_velocity;
  unsigned int status_word;
  unsigned int current_velocity;
  unsigned int current_position;
  unsigned int operation_mode_display;
  unsigned int probe_status;
  unsigned int Probe1_Pos1_Pos_Value;
  unsigned int error_actual_value;
  unsigned int Digital_inputs;
  unsigned int Error_Code;
} offset[1];


/* Master 0, Slave 0, "ZeroErr Driver"
 * Vendor ID:       0x5a65726f
 * Product code:    0x00029252
 * Revision number: 0x00000001
 */
ec_pdo_entry_info_t slave_0_pdo_entries[] = {
    {0x6040, 0x00, 16}, /* Control Word */
    {0x6060, 0x00, 8},  /* Modes of operation  */
    {0x607a, 0x00, 32}, /* Target position */
    {0x60b8, 0x00, 16}, /* Touch Probe Function */

    {0x603f, 0x00, 16}, /* Error Code */
    {0x6041, 0x00, 16}, /* Status Word */
    {0x6064, 0x00, 32}, /* Position actual value */
    {0x6061, 0x00, 8},  /* Modes of operation display  */
    {0x60b9, 0x00, 16}, /* Touch Probe Status */
    {0x60ba, 0x00, 32}, /* Touch Probe1 Pos1 Pos Value */
    {0x60f4, 0x00, 32}, /* Following error actual value */
    {0x60fd, 0x00, 32}, /* Digital inputs */
    {0x213f, 0x00, 16}, /* Servo Error Code */
};

ec_pdo_info_t slave_0_pdos[] = {
    {0x1600, 4, slave_0_pdo_entries + 0}, /* 1st RxPDO-Mapping */
    {0x1a00, 9, slave_0_pdo_entries + 4}, /* 1st TxPDO-Mapping */
};

ec_sync_info_t slave_0_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, NULL, EC_WD_DISABLE},
    {1, EC_DIR_INPUT, 0, NULL, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, slave_0_pdos + 0, EC_WD_ENABLE},
    {3, EC_DIR_INPUT, 1, slave_0_pdos + 1, EC_WD_DISABLE},
    {0xff}
};

// const static ec_pdo_entry_reg_t domain_regs[] = {
//     //  {Alias, Position, Vendor ID, Product Code, PDO Index, -Subindex, Offset}
//     {AnaInSlavePos, ZeroErr, 0x6041, 0x00,&pdos.Status_Word},
//     {AnaInSlavePos, ZeroErr, 0x6040, 0x00, &pdos.Control_word},
//     {AnaInSlavePos, ZeroErr, 0x607a, 0x00, &pdos.Target_Position},
//     {AnaInSlavePos, ZeroErr, 0x6064, 0x00, &pdos.Position_Actual_Value}
// };

const static ec_pdo_entry_reg_t domainServoInput_regs[] = {
    {X3E_Pos1, X3E_VID_PID, 0x603F, 0, &offset[0].error_code},
    {X3E_Pos1, X3E_VID_PID, 0x6041, 0, &offset[0].status_word},
    {X3E_Pos1, X3E_VID_PID, 0x6064, 0, &offset[0].current_position},
    {X3E_Pos1, X3E_VID_PID, 0x6061, 0, &offset[0].operation_mode_display},
    {X3E_Pos1, X3E_VID_PID, 0x60B9, 0, &offset[0].probe_status},
    {X3E_Pos1, X3E_VID_PID, 0x60Ba, 0, &offset[0].Probe1_Pos1_Pos_Value},
    {X3E_Pos1, X3E_VID_PID, 0x60F4, 0, &offset[0].error_actual_value},
    {X3E_Pos1, X3E_VID_PID, 0x60FD, 0, &offset[0].Digital_inputs},
    {X3E_Pos1, X3E_VID_PID, 0x213F, 0, &offset[0].Error_Code},

    {X3E_Pos2, X3E_VID_PID, 0x603F, 0, &offset[1].error_code},
    {X3E_Pos2, X3E_VID_PID, 0x6041, 0, &offset[1].status_word},
    {X3E_Pos2, X3E_VID_PID, 0x6064, 0, &offset[1].current_position},
    {X3E_Pos2, X3E_VID_PID, 0x6061, 0, &offset[1].operation_mode_display},
    {X3E_Pos2, X3E_VID_PID, 0x60B9, 0, &offset[1].probe_status},
    {X3E_Pos2, X3E_VID_PID, 0x60Ba, 0, &offset[1].Probe1_Pos1_Pos_Value},
    {X3E_Pos2, X3E_VID_PID, 0x60F4, 0, &offset[1].error_actual_value},
    {X3E_Pos2, X3E_VID_PID, 0x60FD, 0, &offset[1].Digital_inputs},
    {X3E_Pos2, X3E_VID_PID, 0x213F, 0, &offset[1].Error_Code},

    {X3E_Pos3, X3E_VID_PID, 0x603F, 0, &offset[2].error_code},
    {X3E_Pos3, X3E_VID_PID, 0x6041, 0, &offset[2].status_word},
    {X3E_Pos3, X3E_VID_PID, 0x6064, 0, &offset[2].current_position},
    {X3E_Pos3, X3E_VID_PID, 0x6061, 0, &offset[2].operation_mode_display},
    {X3E_Pos3, X3E_VID_PID, 0x60B9, 0, &offset[2].probe_status},
    {X3E_Pos3, X3E_VID_PID, 0x60Ba, 0, &offset[2].Probe1_Pos1_Pos_Value},
    {X3E_Pos3, X3E_VID_PID, 0x60F4, 0, &offset[2].error_actual_value},
    {X3E_Pos3, X3E_VID_PID, 0x60FD, 0, &offset[2].Digital_inputs},
    {X3E_Pos3, X3E_VID_PID, 0x213F, 0, &offset[2].Error_Code},

    {X3E_Pos4, X3E_VID_PID, 0x603F, 0, &offset[3].error_code},
    {X3E_Pos4, X3E_VID_PID, 0x6041, 0, &offset[3].status_word},
    {X3E_Pos4, X3E_VID_PID, 0x6064, 0, &offset[3].current_position},
    {X3E_Pos4, X3E_VID_PID, 0x6061, 0, &offset[3].operation_mode_display},
    {X3E_Pos4, X3E_VID_PID, 0x60B9, 0, &offset[3].probe_status},
    {X3E_Pos4, X3E_VID_PID, 0x60Ba, 0, &offset[3].Probe1_Pos1_Pos_Value},
    {X3E_Pos4, X3E_VID_PID, 0x60F4, 0, &offset[3].error_actual_value},
    {X3E_Pos4, X3E_VID_PID, 0x60FD, 0, &offset[3].Digital_inputs},
    {X3E_Pos4, X3E_VID_PID, 0x213F, 0, &offset[3].Error_Code},

    {X3E_Pos5, X3E_VID_PID, 0x603F, 0, &offset[4].error_code},
    {X3E_Pos5, X3E_VID_PID, 0x6041, 0, &offset[4].status_word},
    {X3E_Pos5, X3E_VID_PID, 0x6064, 0, &offset[4].current_position},
    {X3E_Pos5, X3E_VID_PID, 0x6061, 0, &offset[4].operation_mode_display},
    {X3E_Pos5, X3E_VID_PID, 0x60B9, 0, &offset[4].probe_status},
    {X3E_Pos5, X3E_VID_PID, 0x60Ba, 0, &offset[4].Probe1_Pos1_Pos_Value},
    {X3E_Pos5, X3E_VID_PID, 0x60F4, 0, &offset[4].error_actual_value},
    {X3E_Pos5, X3E_VID_PID, 0x60FD, 0, &offset[4].Digital_inputs},
    {X3E_Pos5, X3E_VID_PID, 0x213F, 0, &offset[4].Error_Code},

    {X3E_Pos6, X3E_VID_PID, 0x603F, 0, &offset[5].error_code},
    {X3E_Pos6, X3E_VID_PID, 0x6041, 0, &offset[5].status_word},
    {X3E_Pos6, X3E_VID_PID, 0x6064, 0, &offset[5].current_position},
    {X3E_Pos6, X3E_VID_PID, 0x6061, 0, &offset[5].operation_mode_display},
    {X3E_Pos6, X3E_VID_PID, 0x60B9, 0, &offset[5].probe_status},
    {X3E_Pos6, X3E_VID_PID, 0x60Ba, 0, &offset[5].Probe1_Pos1_Pos_Value},
    {X3E_Pos6, X3E_VID_PID, 0x60F4, 0, &offset[5].error_actual_value},
    {X3E_Pos6, X3E_VID_PID, 0x60FD, 0, &offset[5].Digital_inputs},
    {X3E_Pos6, X3E_VID_PID, 0x213F, 0, &offset[5].Error_Code},

    {}
};

const static ec_pdo_entry_reg_t domainServoOutput_regs[] = {

    {X3E_Pos1, X3E_VID_PID, 0x6040, 0, &offset[0].ctrl_word},
    {X3E_Pos1, X3E_VID_PID, 0x6060, 0, &offset[0].operation_mode},
    {X3E_Pos1, X3E_VID_PID, 0x607A, 0, &offset[0].target_Pose},
    {X3E_Pos1, X3E_VID_PID, 0x60b8, 0, &offset[0].probe_function},

        {X3E_Pos2, X3E_VID_PID, 0x6040, 0, &offset[1].ctrl_word},
    {X3E_Pos2, X3E_VID_PID, 0x6060, 0, &offset[1].operation_mode},
    {X3E_Pos2, X3E_VID_PID, 0x607A, 0, &offset[1].target_Pose},
    {X3E_Pos2, X3E_VID_PID, 0x60b8, 0, &offset[1].probe_function},

    {X3E_Pos3, X3E_VID_PID, 0x6040, 0, &offset[2].ctrl_word},
    {X3E_Pos3, X3E_VID_PID, 0x6060, 0, &offset[2].operation_mode},
    {X3E_Pos3, X3E_VID_PID, 0x607A, 0, &offset[2].target_Pose},
    {X3E_Pos3, X3E_VID_PID, 0x60b8, 0, &offset[2].probe_function},

    {X3E_Pos4, X3E_VID_PID, 0x6040, 0, &offset[3].ctrl_word},
    {X3E_Pos4, X3E_VID_PID, 0x6060, 0, &offset[3].operation_mode},
    {X3E_Pos4, X3E_VID_PID, 0x607A, 0, &offset[3].target_Pose},
    {X3E_Pos4, X3E_VID_PID, 0x60b8, 0, &offset[3].probe_function},

    {X3E_Pos5, X3E_VID_PID, 0x6040, 0, &offset[4].ctrl_word},
    {X3E_Pos5, X3E_VID_PID, 0x6060, 0, &offset[4].operation_mode},
    {X3E_Pos5, X3E_VID_PID, 0x607A, 0, &offset[4].target_Pose},
    {X3E_Pos5, X3E_VID_PID, 0x60b8, 0, &offset[4].probe_function},

    {X3E_Pos6, X3E_VID_PID, 0x6040, 0, &offset[5].ctrl_word},
    {X3E_Pos6, X3E_VID_PID, 0x6060, 0, &offset[5].operation_mode},
    {X3E_Pos6, X3E_VID_PID, 0x607A, 0, &offset[5].target_Pose},
    {X3E_Pos6, X3E_VID_PID, 0x60b8, 0, &offset[5].probe_function},

    {}

};



bool igh_configure();
void igh_stop();
void igh_cleanup();
int *igh_get_switch_state();
int *igh_get_curr_pos();
int *igh_update(int *offset_);
void igh_home_position();
void ini_driver(void);
int *igh_get_home_pos();

int *igh_read();
void *igh_write(int *offset_);


int loop_flag = 0;
int eth_curr_pos_[NSLAVE];
int eth_tar_pos_[NSLAVE];
int eth_home_pos_[NSLAVE] = {-3680000,710000,149052,-223608,-1648000,360646918};
int home_position_offset_[NSLAVE];
int state_[NSLAVE];


//RT_TASK my_task;
#endif
