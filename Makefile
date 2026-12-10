CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
LDLIBS  = -lm -lpthread

SRC = src/plant.c src/pi.c src/experiment.c
OBJ = $(SRC:.c=.o)

all: jitlab tests/test_lab

jitlab: $(OBJ) src/main.o
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

tests/test_lab: $(OBJ) tests/test_lab.o
	$(CC) $(CFLAGS) -Isrc -o $@ $^ $(LDLIBS)

tests/test_lab.o: tests/test_lab.c
	$(CC) $(CFLAGS) -Isrc -c -o $@ $<

test: tests/test_lab
	./tests/test_lab

clean:
	rm -f src/*.o tests/*.o jitlab tests/test_lab

.PHONY: all test clean
