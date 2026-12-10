CC ?= gcc
CFLAGS ?= -std=c99 -Wall -Wextra -Werror -I..
TARGET = test_core
SRCS = test_core.c ../mecanum.c ../odometry.c
LDLIBS = -lm

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) -o $@ $(SRCS) $(LDLIBS)

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)
