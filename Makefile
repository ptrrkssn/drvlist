# Makefile for drvlist

OBJS=drvlist.o drive.o scsi.o ata.o nvme.o satl.o utils.o
LIBS=-lcam -lm

CFLAGS=-O3 -g -Wall

all: drvlist

drvlist.o: drvlist.c drvlist.h scsi.h ata.h satl.h nvme.h utils.h

drive.o: drive.c drvlist.h drive.h scsi.h satl.h utils.h
utils.o: utils.c drvlist.h

scsi.o: scsi.c drvlist.h scsi.h ata.h utils.h
ata.o:  ata.c  drvlist.h ata.h utils.h
satl.o: satl.c drvlist.h satl.h ata.h
nvme.o: nvme.c drvlist.h nvme.h utils.h


drvlist: $(OBJS)
	$(CC) -o drvlist $(OBJS) $(LIBS)

clean:
	rm -f drvlist *.o *~ core \#*

push:	clean
	git add -A && git commit -a && git push
