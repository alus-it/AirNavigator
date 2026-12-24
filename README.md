AirNavigator
============

Welcome to AirNavigator repository!  
This is an open source HSI navigation application for TomTom devices.  
For more information about this project: https://www.alus.it/airnavigator  

This is the README file for developers.  
The [readme file for final users](release/README.txt) is located in the release folder.  

Note: This project should be considered today more as an example of aeronautical navigation written in C for Linux embedded devices.  


Preparing the development environment
=====================================

In order to compile C programs to ARM executables through a Linux PC, follow the steps described here. Alternatively, you may consider building your own toolchain.  
1. Start bash and verify that a C source program can be correctly compiled to a Linux executable.
2. Download the toolchain: https://www.alus.it/airnavigator/toolchain_redhat_gcc-3.3.4_glibc-2.3.2-20060131a.tar.gz  
  `$ wget https://www.alus.it/airnavigator/toolchain_redhat_gcc-3.3.4_glibc-2.3.2-20060131a.tar.gz`
3. Unpack the toolchain archive to /usr/local/cross  
  `$ tar -xvzf toolchain_redhat_gcc-3.3.4_glibc-2.3.2-20060131a.tar.gz`  
  `$ sudo mkdir /usr/local/cross`  
  `$ sudo mv gcc-3.3.4_glibc-2.3.2 /usr/local/cross/`  
4. Perform then the following links:  
  `$ cd /usr/local/cross/gcc-3.3.4_glibc-2.3.2/arm-linux/sys-root/usr/include/asm`  
  `$ sudo ln -s arch-s3c2410 arch`  
  `$ sudo ln -s proc-armv proc`  
  This is because the TTGO processor is a SAMSUNG ELECTRONICS S3C2410 (Arm920T), 32-bit architecture (so armv, while armo is for the old 26-bit ones).  
5. To cross-compile on 64 bit make sure to have installed the GNU C 32-bit shared libraries for AMD64  
  `$ sudo apt install libc6-i386`  
6. Optionally export the PATH:  
  `export PATH=$PATH:/usr/local/cross/gcc-3.3.4_glibc-2.3.2/bin`  
7. The cross compiler is now ready!

Using Visual Studio Code
========================

Open the repository root folder in Visual Studio Code and install the recommended
C/C++ extension when prompted. The workspace is configured to use the ARM
cross-compiler and the project's include directories for IntelliSense. Run the
default build task with `Ctrl+Shift+B` to build using the Makefile.


Compiling AirNavigator
======================

Having the toolchain installed you can then compile AirNavigator, go to his folder and type:  
  `$ make all`  

With the command:  
  `$ make zip`  

The make process will produce automatically the two distributions zip files.  

And with:  
  `$ make upload`  

The make process will update only the AirNavigator executable on your TomTom connected via USB; so the application must be, the first time, installed as described in the [release readme file](release/README.txt).  
In this case the TomTom disk is expected to be mounted under: /media/your_username/TOMTOM/  


Contacts
========

Author: Alberto Realis-Luc  
Web: https://www.alus.it/airnavigator/  
E-mail: airnavigator@alus.it  
