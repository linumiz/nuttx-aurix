# ##############################################################################
# arch/tricore/src/common/CMakeLists.txt
#
# SPDX-License-Identifier: Apache-2.0
#
# Licensed to the Apache Software Foundation (ASF) under one or more contributor
# license agreements.  See the NOTICE file distributed with this work for
# additional information regarding copyright ownership.  The ASF licenses this
# file to you under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License.  You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
# License for the specific language governing permissions and limitations under
# the License.
#
# ##############################################################################

set(SRCS
    tricore_allocateheap.c
    tricore_backtrace.c
    tricore_checkstack.c
    tricore_compiler.c
    tricore_createstack.c
    tricore_csa.c
    tricore_exit.c
    tricore_getintstack.c
    tricore_idle.c
    tricore_initialize.c
    tricore_initialstate.c
    tricore_irq.c
    tricore_nputs.c
    tricore_registerdump.c
    tricore_releasestack.c
    tricore_saveusercontext.c
    tricore_schedulesigaction.c
    tricore_sigdeliver.c
    tricore_stackframe.c
    tricore_stm.c
    tricore_svcall.c
    tricore_switchcontext.c
    tricore_tcbinfo.c
    tricore_trapcall.c
    tricore_usestack.c
    tricore_interrupt.S
    tricore_trap.S
    tricore_lib.S)

if(CONFIG_BUILD_PROTECTED OR CONFIG_BUILD_KERNEL)
  list(APPEND SRCS tricore_task_start.c tricore_pthread_start.c
       tricore_signal_dispatch.c)

  if(CONFIG_BUILD_PROTECTED)
    target_sources(arch_interface PRIVATE tricore_signal_handler.c)
  endif()
endif()

if(CONFIG_SPINLOCK)
  list(APPEND SRCS tricore_testset.c)
endif()

if(CONFIG_SMP)
  list(APPEND SRCS tricore_cpustart.c)
endif()

if(CONFIG_TC3X_GPT1_PWM OR CONFIG_TC3X_GPT2_PWM OR CONFIG_TC4X_GPT1_PWM OR CONFIG_TC4X_GPT2_PWM)
  list(APPEND SRCS tricore_gpt12_pwm.c)
endif()

if(CONFIG_ARCH_USE_MPU)
  list(APPEND SRCS tricore_mpu.c tricore_mpuinit.c)
endif()

if(CONFIG_ARCH_ADDRENV)
  list(APPEND SRCS tricore_addrenv.c)
endif()

if(CONFIG_ARCH_HAVE_FPU)
  list(APPEND SRCS tricore_fpu.c)
endif()

if(CONFIG_TC3X_SMU OR CONFIG_TC4X_SMU)
  list(APPEND SRCS tricore_smu_common.c)
endif()

target_sources(arch PRIVATE ${SRCS})
nuttx_add_aux_library(STARTUP_OBJS crt0.c)
target_compile_options(
  STARTUP_OBJS
  PRIVATE
    $<GENEX_EVAL:$<TARGET_PROPERTY:nuttx_global,NUTTX_ELF_APP_COMPILE_OPTIONS>>)
target_sources(nuttx PRIVATE tricore_doirq.c tricore_head.S)
target_include_directories(
  nuttx SYSTEM PRIVATE ${CMAKE_SOURCE_DIR}/include ${CMAKE_BINARY_DIR}/include
                       ${CMAKE_BINARY_DIR}/include_arch)
