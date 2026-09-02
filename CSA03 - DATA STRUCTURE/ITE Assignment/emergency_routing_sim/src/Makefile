CC = gcc
CFLAGS = -O2 -Wall -Wextra -std=c99
TARGET = emergency_routing

all: $(TARGET)

$(TARGET): emergency_routing.c
	$(CC) $(CFLAGS) -o $(TARGET) emergency_routing.c -lm

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)

.PHONY: all run clean
