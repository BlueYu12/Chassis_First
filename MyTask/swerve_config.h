#ifndef __SWERVE_CONFIG_H__
#define __SWERVE_CONFIG_H__

#include "swerve.h"

/* 舵轮数量：按实际底盘修改（支持 1~8 轮），每轮参数在 swerve_config.c 中填写 */
#define SWERVE_COUNT    4u

void Swerve_Config(SwerveModule_t *mods);

#endif
