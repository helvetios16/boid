# Build de la simulacion de Boids (OpenGL 2.1 + GLFW3, macOS)
CXX      := clang++
CXXFLAGS := -std=c++17 -Wall -Wextra -O2 -DGL_SILENCE_DEPRECATION $(shell pkg-config --cflags glfw3)
LDFLAGS  := $(shell pkg-config --libs glfw3) -framework OpenGL

SRC := $(wildcard src/*.cc)
BIN := boids

all: $(BIN)

$(BIN): $(SRC)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(BIN) $(LDFLAGS)

run: $(BIN)
	./$(BIN)

clean:
	rm -f $(BIN) src/*.o

.PHONY: all run clean
