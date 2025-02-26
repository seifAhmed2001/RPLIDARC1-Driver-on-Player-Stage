CXXFLAGS = $(shell pkg-config --cflags playerc++ opencv4) -g
LDLIBS = $(shell pkg-config --libs playerc++) -lplayercore -lplayerinterface -ltirpc
CC = g++

all: player_laser_client

player_laser_client: player_laser_client.cpp
	$(CC) $(CXXFLAGS) -o player_laser_client player_laser_client.cpp $(LDLIBS)

clean:
	rm -f player_laser_client
