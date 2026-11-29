// CrashHandler.cpp
#include "carshhandler.h"
#include <DbgHelp.h>
#include <iostream>  // For std::cerr if log file fails
#include <fstream>   // For std::ofstream
#include <string>
#include <vector>
#include <iomanip>   // For std::put_time, std::setw, std::setfill
#include <sstream>   // For std::ostringstream
#include <ctime>     // For std::time, std::tm, localtime_s
#include <filesystem>

// 链接 DbgHelp.lib
#pragma comment(lib, "DbgHelp.lib")

// ----------- 调用堆栈记录函数 -----------
void LogCallStack(std::ostream& logStream, PEXCEPTION_POINTERS pExceptionInfo) {
    HANDLE process = GetCurrentProcess();
    HANDLE thread = GetCurrentThread();

    // 初始化 DbgHelp
    // 注意：SymInitialize 应该只被调用一次。如果 MyUnhandledExceptionFilter 可能被多次（不太可能）或并发调用，
    // 需要更复杂的初始化/清理管理。对于典型的崩溃，单次调用是OK的。
    if (!SymInitialize(process, NULL, TRUE)) {
        logStream << "SymInitialize failed. Error: " << GetLastError() << std::endl;
        // 如果连符号都初始化不了，后续的堆栈跟踪意义不大
        // 但为了Minidump，我们还是继续
    }
    // 可选: SymSetOptions(SYMOPT_LOAD_LINES | SYMOPT_UNDNAME);

    CONTEXT contextRecord;
    if (pExceptionInfo) {
        memcpy(&contextRecord, pExceptionInfo->ContextRecord, sizeof(CONTEXT));
    } else {
        // 如果没有异常信息，捕获当前上下文 (这在崩溃处理器之外调用时才有用)
        // 在 MyUnhandledExceptionFilter 中，pExceptionInfo 通常是有的。
        RtlCaptureContext(&contextRecord);
    }

    STACKFRAME64 stackFrame = {};
    stackFrame.AddrPC.Mode = AddrModeFlat;
    stackFrame.AddrFrame.Mode = AddrModeFlat;
    stackFrame.AddrStack.Mode = AddrModeFlat;

#ifdef _M_IX86 // For x86
    stackFrame.AddrPC.Offset = contextRecord.Eip;
    stackFrame.AddrFrame.Offset = contextRecord.Ebp;
    stackFrame.AddrStack.Offset = contextRecord.Esp;
    DWORD machineType = IMAGE_FILE_MACHINE_I386;
#elif _M_X64 // For x64
    stackFrame.AddrPC.Offset = contextRecord.Rip;
    // Rbp 通常作为帧指针，但有时优化会移除它。Rsp 是栈指针。
    // 如果 PDB 可用且堆栈帧标准，StackWalk64 可以处理。
    stackFrame.AddrFrame.Offset = contextRecord.Rbp; // 或者 contextRecord.Rsp
    stackFrame.AddrStack.Offset = contextRecord.Rsp;
    DWORD machineType = IMAGE_FILE_MACHINE_AMD64;
#else
#error "Platform not supported for stack walking"
    // 避免编译错误，可以设置一个默认值，但它不会工作
    // DWORD machineType = 0;
#endif

    char symbolBuffer[sizeof(SYMBOL_INFO) + MAX_SYM_NAME * sizeof(TCHAR)];
    PSYMBOL_INFO pSymbol = (PSYMBOL_INFO)symbolBuffer;
    pSymbol->SizeOfStruct = sizeof(SYMBOL_INFO);
    pSymbol->MaxNameLen = MAX_SYM_NAME;

    IMAGEHLP_LINE64 lineInfo;
    lineInfo.SizeOfStruct = sizeof(IMAGEHLP_LINE64);

    logStream << "Call Stack:" << std::endl;
    for (ULONG frame = 0; ; ++frame) {
        BOOL result = StackWalk64(
            machineType,
            process,
            thread,
            &stackFrame,
            &contextRecord,
            NULL,
            SymFunctionTableAccess64,
            SymGetModuleBase64,
            NULL
            );

        if (!result || stackFrame.AddrPC.Offset == 0) {
            if (frame == 0) logStream << "  <Could not walk the stack.>" << std::endl;
            break;
        }

        logStream << "Frame " << std::setfill('0') << std::setw(2) << frame << ": ";
        logStream << "0x" << std::hex << std::setfill('0') << std::setw(sizeof(void*) * 2) << stackFrame.AddrPC.Offset << std::dec;

        DWORD64 displacement = 0;
        if (SymFromAddr(process, stackFrame.AddrPC.Offset, &displacement, pSymbol)) {
            logStream << " " << pSymbol->Name;
            if (displacement != 0) {
                logStream << " +0x" << std::hex << displacement << std::dec;
            }

            DWORD lineDisplacement = 0;
            if (SymGetLineFromAddr64(process, stackFrame.AddrPC.Offset, &lineDisplacement, &lineInfo)) {
                logStream << " (" << lineInfo.FileName << ":" << lineInfo.LineNumber << ")";
            }
        } else {
            // 获取模块信息，即使没有符号
            IMAGEHLP_MODULE64 moduleInfo;
            ZeroMemory(&moduleInfo, sizeof(IMAGEHLP_MODULE64));
            moduleInfo.SizeOfStruct = sizeof(IMAGEHLP_MODULE64);
            if (SymGetModuleInfo64(process, stackFrame.AddrPC.Offset, &moduleInfo)) {
                logStream << " (in " << moduleInfo.ImageName << ")";
            } else {
                logStream << " (Symbols not found or unknown location. Error: " << GetLastError() << ")";
            }
        }
        logStream << std::endl;
    }

    SymCleanup(process); // 清理符号处理
}

// ----------- 自定义的未处理异常过滤器 -----------
LONG WINAPI MyUnhandledExceptionFilter(_In_ PEXCEPTION_POINTERS pExceptionInfo) {
    // 提前声明，以防万一日志或转储创建本身也崩溃 (尽管可能性小)
    // 这样至少我们尝试过了。
    OutputDebugStringA("MyUnhandledExceptionFilter: Entered custom exception filter.\n");

    std::string errorFolder = "Error";
    if (!std::filesystem::exists(errorFolder)) {
        if (!std::filesystem::create_directory(errorFolder)) {
            OutputDebugStringA("MyUnhandledExceptionFilter: Failed to create Error folder. Saving to current directory.\n");
            errorFolder = "."; // 回退到当前目录
        }
    }

    // 2. 创建文件名 (包含时间戳)
    std::time_t t = std::time(nullptr);
    std::tm tm_info;
    localtime_s(&tm_info, &t);

    std::ostringstream fileTimestampStream;
    fileTimestampStream << std::put_time(&tm_info, "%Y%m%d_%H%M%S");
    std::string timestampStr = fileTimestampStream.str();

    // 构建包含错误文件夹的完整路径
    std::string dumpFileName = errorFolder + "\\crash_dump_" + timestampStr + ".dmp";
    std::string logFileName = errorFolder + "\\crash_log_" + timestampStr + ".txt";

    // 使用 std::ios::out | std::ios::app 以防多次调用（理论上不应发生）
    std::ofstream logFile(logFileName, std::ios::out | std::ios::app);
    if (logFile.is_open()) {
        logFile << "==================================================" << std::endl;
        logFile << "Unhandled Exception Occurred at " << std::put_time(&tm_info, "%Y-%m-%d %H:%M:%S") << std::endl;
        logFile << "Exception Code: 0x" << std::hex << pExceptionInfo->ExceptionRecord->ExceptionCode << std::dec << std::endl;
        logFile << "Exception Flags: " << pExceptionInfo->ExceptionRecord->ExceptionFlags << std::endl;
        logFile << "Exception Address: 0x" << std::hex << pExceptionInfo->ExceptionRecord->ExceptionAddress << std::dec << std::endl;
        logFile << "NumberParameters: " << pExceptionInfo->ExceptionRecord->NumberParameters << std::endl;
        for(DWORD i=0; i < pExceptionInfo->ExceptionRecord->NumberParameters; ++i) {
            logFile << "  Parameter[" << i << "]: 0x" << std::hex << pExceptionInfo->ExceptionRecord->ExceptionInformation[i] << std::dec << std::endl;
        }
        logFile << "--------------------------------------------------" << std::endl;

        // 记录调用堆栈 (这里的SymInitialize/Cleanup由LogCallStack处理)
        LogCallStack(logFile, pExceptionInfo);

        logFile << "--------------------------------------------------" << std::endl;
        logFile << "Minidump will be saved to: " << dumpFileName << std::endl;
        logFile << "==================================================" << std::endl << std::endl;
        logFile.close();
    } else {
        OutputDebugStringA(("MyUnhandledExceptionFilter: Failed to open log file: " + logFileName + "\n").c_str());
        std::cerr << "Failed to open log file: " << logFileName << std::endl;
    }

    // 3. 创建 Minidump 文件
    HANDLE hFile = CreateFileA(
        dumpFileName.c_str(),
        GENERIC_WRITE,
        0,
        NULL,
        CREATE_ALWAYS,
        FILE_ATTRIBUTE_NORMAL | FILE_FLAG_WRITE_THROUGH, // Ensure data is written
        NULL);

    if (hFile != INVALID_HANDLE_VALUE) {
        MINIDUMP_EXCEPTION_INFORMATION mei;
        mei.ThreadId = GetCurrentThreadId();
        mei.ExceptionPointers = pExceptionInfo;
        mei.ClientPointers = FALSE;

        MINIDUMP_TYPE dumpType = (MINIDUMP_TYPE)(
            MiniDumpWithFullMemoryInfo |         // 完整内存信息
            MiniDumpWithHandleData |           // 句柄数据
            MiniDumpWithThreadInfo |           // 线程信息
            MiniDumpWithUnloadedModules |      // 已卸载模块信息
            MiniDumpWithProcessThreadData |    // 进程和线程数据
            MiniDumpWithIndirectlyReferencedMemory // 间接引用的内存
            // MiniDumpWithFullMemory // 包含所有内存，文件可能非常大，谨慎使用
            );

        BOOL bOk = MiniDumpWriteDump(
            GetCurrentProcess(),
            GetCurrentProcessId(),
            hFile,
            dumpType,
            (pExceptionInfo != NULL) ? &mei : NULL,
            NULL,
            NULL);

        if (bOk) {
            OutputDebugStringA(("MyUnhandledExceptionFilter: Minidump saved to " + dumpFileName + "\n").c_str());
            std::cout << "Minidump saved to " << dumpFileName << std::endl;
        } else {
            OutputDebugStringA(("MyUnhandledExceptionFilter: Failed to write minidump. Error: " + std::to_string(GetLastError()) + "\n").c_str());
            std::cerr << "Failed to write minidump. Error: " << GetLastError() << std::endl;
        }
        CloseHandle(hFile);
    } else {
        OutputDebugStringA(("MyUnhandledExceptionFilter: Failed to create minidump file: " + dumpFileName + ". Error: " + std::to_string(GetLastError()) + "\n").c_str());
        std::cerr << "Failed to create minidump file: " << dumpFileName << ". Error: " << GetLastError() << std::endl;
    }

    // 显示一个简单的消息给用户
    // 使用最简单的 Windows API 调用。
    std::string userMessage = "An unexpected error occurred and the application will close.\n\nA crash report has been generated:\n" + dumpFileName + "\n" + logFileName;
    MessageBoxA(NULL, userMessage.c_str(), "Application Error", MB_OK | MB_ICONERROR | MB_TOPMOST);

    return EXCEPTION_EXECUTE_HANDLER;
}
