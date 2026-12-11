#ifndef CTS_STRERROR_H
#define CTS_STRERROR_H

#define CTS_ERR_FMT_STR         "%d(%s)"
#define CTS_ERR_ARG(err)        cts_strerror(err)

/* Text of a negative errno value, for the logs */
const char *cts_strerror(int err);

#endif /* CTS_STRERROR_H */

