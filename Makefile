CXX      := g++
CXXFLAGS := -O2 -std=c++17 -Wall \
            $(shell pkg-config --cflags libusb-1.0) \
            $(shell pkg-config --cflags opencv4)
LDFLAGS  := $(shell pkg-config --libs libusb-1.0) \
            $(shell pkg-config --libs opencv4)

TARGET   := keyence_sz16v
TARGET_WEB := keyence_sz16v_web

CXXFLAGS_WEB := -O2 -std=c++17 -Wall $(shell pkg-config --cflags libusb-1.0)
LDFLAGS_WEB  := $(shell pkg-config --libs libusb-1.0) -lcrypto -lpthread

all: $(TARGET) $(TARGET_WEB)

$(TARGET): src/$(TARGET).cpp
	$(CXX) $(CXXFLAGS) -o $@ $< $(LDFLAGS)
	@echo "Build OK → ./$(TARGET)"

$(TARGET_WEB): src/$(TARGET_WEB).cpp
	$(CXX) $(CXXFLAGS_WEB) -o $@ $< $(LDFLAGS_WEB)
	@echo "Build OK → ./$(TARGET_WEB)"

clean:
	rm -f $(TARGET) $(TARGET_WEB)

.PHONY: all clean
