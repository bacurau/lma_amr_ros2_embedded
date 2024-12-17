#pragma once

#ifdef CONTRACT_ASSERT
#define in_contract(x, ret_value) assert(x)
#else
#define in_contract(x, ret_value) \
  do {                            \
    if (!(x)) {                   \
      return ret_value;           \
    }                             \
  } while (0)
#endif         // CONTRACT_ASSERT
#define expect(x, ret_value) in_contract(x, ret_value)
#define out_contract(x, ret_value) in_contract(x, ret_value)
#define ALWAYS_FAIL (0)


#define min(a, b) ((a) < (b) ? (a) : (b))
