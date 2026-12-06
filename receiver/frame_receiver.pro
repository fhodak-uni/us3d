QT += core gui widgets network
CONFIG += c++17

TARGET = frame_receiver
TEMPLATE = app

SOURCES += main_receiver.cpp receiverwindow.cpp
HEADERS += receiverwindow.h frame_protocol.h
