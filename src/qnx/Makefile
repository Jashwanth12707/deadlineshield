CC = qcc
TARGET = ds_task

CFLAGS = -Wall -Wextra -O2

all: $(TARGET)

$(TARGET): ds_task.c
	$(CC) $(CFLAGS) -o $(TARGET) ds_task.c

clean:
	rm -f $(TARGET)