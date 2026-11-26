################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.c" 

COMPILED_SRCS += \
"Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.src" 

C_DEPS += \
"./Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.d" 

OBJS += \
"Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.o" 


# Each subdirectory must supply rules for building sources it contributes
"Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.src":"../Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.c" "Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc37x "-fC:/Users/hirah/OneDrive/Desktop/WS_Solution_ADS_TSK_P05_Tim_INT_V01/WS_Solution_ADS_TSK_P05_Tim_INT_V01/MOTORBLDCcontrol/TriCore Debug (TASKING)/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Wc-w508 -Ctc37x -Y0 -N0 -Z0 -o "$@" "$<"
"Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.o":"Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.src" "Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-Libraries-2f-iLLD-2f-TC3xx-2f-Tricore-2f-Gtm-2f-Tom-2f-Pwm

clean-Libraries-2f-iLLD-2f-TC3xx-2f-Tricore-2f-Gtm-2f-Tom-2f-Pwm:
	-$(RM) ./Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.d ./Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.o ./Libraries/iLLD/TC3xx/Tricore/Gtm/Tom/Pwm/IfxGtm_Tom_Pwm.src

.PHONY: clean-Libraries-2f-iLLD-2f-TC3xx-2f-Tricore-2f-Gtm-2f-Tom-2f-Pwm

