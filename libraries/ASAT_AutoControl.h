// this is a base class from which the controllers will inherit
// virtual functions are used so that each controller can implement its own version of the functions
// all other controllers will inherit from this class and implement their own version of the functions
#pragma once


class GenericController {
public:

    virtual ~GenericController() = default;
    virtual double update(double target, double position, double vel, double dt) = 0;
    virtual void reset() = 0;

};

