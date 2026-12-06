QT += core gui network
CONFIG += c++17 console

TARGET = frame_sender
TEMPLATE = app

SOURCES += main_sender.cpp usgfw2capture.cpp
HEADERS += usgfw2capture.h frame_protocol.h

# Note: main_sender.cpp defines a QObject-derived class inline and ends with
# #include "main_sender.moc" -- qmake's moc step picks this up automatically
# from SOURCES, no extra config needed.
