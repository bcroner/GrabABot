#pragma once

#include <iostream>
#include <vector>
#include <memory>
#include <cmath>

// Abstract Sensor Interface for off-the-shelf components
class ISensor {
public:
    virtual ~ISensor() = default;
    virtual void poll() = 0;
    virtual float readValue() const = 0;
};

// Abstract Actuator Interface for standard PWM/stepper controllers
class IActuator {
public:
    virtual ~IActuator() = default;
    virtual void setPosition(float target) = 0;
    virtual float getPosition() const = 0;
};

// Mock implementation for development without hardware connected
class MockServo : public IActuator {
private:
    float currentPosition = 0.0f;
public:
    void setPosition(float target) override {
        // Simulate smooth movement toward target
        currentPosition += (target - currentPosition) * 0.2f;
        std::cout << "[MockServo] Position updated to: " << currentPosition << "\n";
    }
    float getPosition() const override {
        return currentPosition;
    }
};
