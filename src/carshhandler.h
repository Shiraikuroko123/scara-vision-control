#ifndef CRASH_HANDLER_H
#define CRASH_HANDLER_H

#include<windows.h>
#include <ostream>

LONG WINAPI MyUnhandledExceptionFilter(_In_ PEXCEPTION_POINTERS pExceptionInfo);
void LogCallStack(std::ostream& logStream, PEXCEPTION_POINTERS pExceptionInfo);

#endif
