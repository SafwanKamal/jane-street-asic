"""Use just the UART interface of the Nexys 4 DDR's FT2232H on Windows."""
import ctypes as c

from .protocol import BAUD


def check(result, operation):
    if result:
        raise OSError(f"{operation} failed (D2XX status {result})")


def uart_serial(driver):
    count = c.c_uint()
    check(driver.FT_CreateDeviceInfoList(c.byref(count)), "list devices")
    candidates = []
    for i in range(count.value):
        flags, kind, pid, location = [c.c_uint() for _ in range(4)]
        name, desc = c.create_string_buffer(64), c.create_string_buffer(128)
        handle = c.c_void_p()
        check(driver.FT_GetDeviceInfoDetail(
            i, c.byref(flags), c.byref(kind), c.byref(pid), c.byref(location),
            name, desc, c.byref(handle)), "read device info")
        if (pid.value == 0x04036010 and name.value.startswith(b"210292")
                and name.value.endswith(b"B") and desc.value == b"Digilent USB Device B"):
            candidates.append(name.value)
    if len(candidates) != 1:
        raise OSError(f"Expected one free Nexys 4 DDR UART, found {len(candidates)}. "
                      "Check the PROG cable, board power and other serial apps.")
    return candidates[0]


class USB:
    def __enter__(self):
        if not hasattr(c, "WinDLL"):
            raise OSError("This hardware transport uses Windows D2XX")
        d = self.driver = c.WinDLL("ftd2xx.dll", winmode=0x800)
        h = self.handle = c.c_void_p()
        check(d.FT_OpenEx(uart_serial(d), 1, c.byref(h)), "open UART")
        try:
            check(d.FT_SetBaudRate(h, BAUD), "baud rate")
            check(d.FT_SetDataCharacteristics(h, 8, 0, 0), "8N1")
            check(d.FT_SetFlowControl(h, 0, 0, 0), "flow control")
            check(d.FT_SetTimeouts(h, 500, 500), "timeouts")
            check(d.FT_SetLatencyTimer(h, 2), "latency")
            check(d.FT_Purge(h, 3), "clear UART buffers")
        except BaseException:
            d.FT_Close(h)
            raise
        return self

    def __exit__(self, *exc):
        result = self.driver.FT_Close(self.handle)
        if not exc[0]:
            check(result, "close UART")

    def read(self, size):
        buf = c.create_string_buffer(size)
        actual = c.c_uint()
        check(self.driver.FT_Read(self.handle, buf, size, c.byref(actual)), "read")
        if actual.value != size:
            raise TimeoutError(f"UART read got {actual.value}/{size} bytes. "
                               "Check that Live is loaded and BTNC is released.")
        return buf.raw

    def exchange(self, request):
        actual = c.c_uint()
        check(self.driver.FT_Write(self.handle, request, len(request), c.byref(actual)), "write")
        if actual.value != len(request):
            raise OSError("Incomplete write. Check status before repeating the command.")
        header = self.read(5)
        if header[:2] != b"\x5a\xa5" or header[4] > 240:
            raise ValueError("invalid UART response header")
        return header + self.read(header[4] + 2)
