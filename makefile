# VEXcode makefile 2019_03_26_01

# show compiler output
VERBOSE = 0

# include toolchain options
include vex/mkenv.mk

# location of the project source cpp and c files
SRC_C  = $(wildcard src/*.cpp) 
SRC_C += $(wildcard src/*.c)
SRC_C += $(wildcard src/*/*.cpp) 
SRC_C += $(wildcard src/*/*.c)

OBJ = $(addprefix $(BUILD)/, $(addsuffix .o, $(basename $(SRC_C))) )

# location of include files that c and cpp files depend on
SRC_H  = $(wildcard include/*.h include/*/*.h)

# additional dependancies
SRC_A  = makefile include/auton_menu_generated.h

# project header file locations
INC_F  = include

# build targets
all: $(BUILD)/$(PROJECT).bin

# Regenerates the auton menu from src/autons.cpp. The leading '-' keeps the
# build going on computers without python3 (e.g. Windows), using the
# include/auton_menu_generated.h already in the repo. If you add or rename an
# auton on such a computer, update that header by hand.
include/auton_menu_generated.h: src/autons.cpp tools/generate_auton_menu.py tools/rec_to_auton.py
	-python3 -B tools/generate_auton_menu.py $< $@

# include build rules
include vex/mkrules.mk
