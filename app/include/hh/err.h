/* Application error codes. Adapters translate SDK errors into these at the boundary. */
#ifndef HH_ERR_H
#define HH_ERR_H

typedef enum
{
    HH_OK = 0,
    HH_ERR_INVALID,   /* malformed input or argument */
    HH_ERR_RANGE,     /* value outside its documented range */
    HH_ERR_NOT_FOUND, /* unknown key, missing device, absent item */
    HH_ERR_BOUNDS,    /* output buffer or table capacity exceeded */
    HH_ERR_TIMEOUT,
    HH_ERR_BUS, /* I2C/UART transport failure */
    HH_ERR_CRC,
    HH_ERR_STATE, /* operation not valid in the current state */
} hh_err_t;

#endif
