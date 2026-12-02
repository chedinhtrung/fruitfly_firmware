#include "optical_flow.hpp"
#include "config.hpp"
#include "mathutils.hpp"
#include "logging.hpp"

OpticalFlow::OpticalFlow(OpticalFlowDriver &driver) : driver_(driver) {}

bool OpticalFlow::setup()
{
    if (!driver_.setup())
    {
        // Placeholder: optional optical flow setup error handling.
        return false;
    }

    return true;
}

bool OpticalFlow::read(MTF02Data &out)
{
    if (driver_.read(out))
    {
        out.timestamp -= FLOW_DELAY_US; // adjust back to real world timestamp of the measured state
        return true;
    }
    return false;
}
