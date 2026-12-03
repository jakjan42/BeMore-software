# Compiler and flags
CC=cc
CFLAGS=-Wall -Wextra -pedantic -O2 -I./src -I./vendor
LDFLAGS=

# Directories
SRC_DIR=./src
VENDOR_DIR=./vendor
BUILD_DIR=./build
TARGET=bemored

# Define your source file names (basenames relative to their respective directories)
CSOURCES = bemored.c
VENDOR_SOURCES = tomlc17.c

# Generate corresponding object file paths in the build directory
OBJS = $(addprefix $(BUILD_DIR)/, $(CSOURCES:.c=.o) $(VENDOR_SOURCES:.c=.o))

# Default target
all: $(BUILD_DIR) $(TARGET)

# Ensure the build directory exists
$(BUILD_DIR):
	mkdir -p $@

# Link object files into the final executable
$(TARGET): $(OBJS)
	$(CC) $(OBJS) -o $@ $(LDFLAGS)

# Compile C source files from ./src
$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

# Compile C source files from ./vendor
$(BUILD_DIR)/%.o: $(VENDOR_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

# Clean up build artifacts and executable
clean:
	rm -rf $(BUILD_DIR) $(TARGET)

.PHONY: all clean
