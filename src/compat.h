#ifndef _COMPAT_H_
#define _COMPAT_H_

#ifdef _MSC_VER
  // Windows / MSVC
  #include <io.h>        // for _access
  #include <direct.h>    // for _mkdir

  // 定义与 POSIX 下相同的宏
  #ifndef F_OK
    #define F_OK 0
  #endif
  #ifndef R_OK
    #define R_OK 4
  #endif
  #ifndef W_OK
    #define W_OK 2
  #endif
  #ifndef X_OK
    #define X_OK 1
  #endif

#ifndef ACCESSPERMS
#define ACCESSPERMS (0777)
#endif


  // 让 'access' 映射到 '_access'
  #ifndef access
    #define access _access
  #endif

  // 让 'mkdir' 映射到 '_mkdir'
  // 注意: _mkdir() 不支持 mode
  #ifndef mkdir
    #define mkdir(dirname, mode) _mkdir(dirname)
  #endif

#else
  // Unix / POSIX
  #include <unistd.h>    // for access
  #include <sys/stat.h>  // for mkdir
#endif


#endif