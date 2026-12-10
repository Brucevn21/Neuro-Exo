#/**
# * PURPOSE: To provide a Makefile that will allow for compilation of code.
# * BY: Lianne Sánchez-Rodríguez & José J. González-España
# * INSTITUTION: University of Houston
# **/
    APPNAME = test_i
    SRC = *.cpp

##############################
## Edit the lines below if any special libraries need to be linked
## or include directories need to be searched
#############################

    LIBS = -lsoc

#############################
# Should not need to edit anything below here under normal circumstances
############################

# The C++ compiler we are using, and our preferred flags
    CPP = g++
    CPPFLAGS = -g -O3 -I/usr/include/eigen3
    CPPFLAGSAFTER = -o

# How to build a .o file from a .cpp file

test_i: test_i.cpp imu.hpp amp.hpp 
	$(CPP) $(CPPFLAGS) $(SRC) $(CPPFLAGSAFTER) test_i $(LIBS) FIR-filter-class/filt.cpp  


# Strip off the .cc, .c, and .cpp suffixes for all files in SRC and replace them with .o.  These object files are our dependencies for building the target
#OBJ = $(addsuffix .o, $(basename $(SRC)))

# The target APPNAME depends on the OBJ files
#$(APPNAME): $(OBJ)
#	$(CPP) $(CPPFLAGS) -o $@ $(OBJ) $(LIBS)

# clean up by removing .o files and the executable
# ***the "rm" lines below must be preceded by a TAB****
clean:
	rm -f $(OBJ) $(APPNAME).exe Makefile.am

#//g++ -o test_i test_i.cpp -lsoc FIR-filter-class/filt.cpp
