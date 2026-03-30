//! @file main.go
//! @brief I2C communication tool with TOML configuration support.
//! @details Provides masked read/write operations, multi-byte register addresses,
//!          detailed execution logs and statistics.
//! @author Assistant
//! @date 2025

package main

import (
	"flag"
	"fmt"
	"log"
	"os"
	"syscall"
	"time"
	"unsafe"

	"github.com/BurntSushi/toml"
)

//! I2C message flags (from linux/i2c-dev.h)
const (
	I2C_M_RD   = 0x0001 // read data, from slave to master
	I2C_M_TEN  = 0x0010 // ten bit address
	I2C_M_RECV_LEN = 0x0400 // length will be first received byte
)

//! i2c_msg represents one I2C transaction.
type i2c_msg struct {
	addr  uint16
	flags uint16
	len   uint16
	buf   uintptr
}

//! i2c_rdwr_ioctl_data is used with I2C_RDWR ioctl.
type i2c_rdwr_ioctl_data struct {
	msgs  uintptr
	nmsgs uint32
}

//! I2C_RDWR ioctl request number (platform specific, typically 0x0707)
const I2C_RDWR = 0x0707

//! Global I2C bus file descriptor
var i2cFd int

//! Statistics counters
var (
	totalOps   int
	successOps int
	failOps    int
)

//! Global configuration
type Config struct {
	Bus     string      `toml:"bus"`      // I2C bus device path, e.g. "/dev/i2c-1"
	DelayMs int         `toml:"delay_ms"` // delay in milliseconds between operations
	Ops     []Operation `toml:"ops"`      // list of operations
}

//! Single operation
type Operation struct {
	Type string `toml:"type"` // "r" for read, "w" for write
	Dev  int    `toml:"dev"`  // I2C device address (7-bit, e.g. 0x38)
	Reg  int    `toml:"reg"`  // register address (8-bit or 16-bit)
	Val  int    `toml:"val"`  // value to write or expected value for read
	Mask int    `toml:"mask"` // mask for bitwise operations (0 means no mask)
}

//! validateOperation checks the validity of an operation.
func validateOperation(op *Operation) error {
	if op.Type != "r" && op.Type != "w" {
		return fmt.Errorf("type must be 'r' or 'w', got '%s'", op.Type)
	}
	if op.Dev < 0 || op.Dev > 0x7F {
		return fmt.Errorf("dev address out of range (0-0x7F): 0x%X", op.Dev)
	}
	if op.Reg < 0 || op.Reg > 0xFFFF {
		return fmt.Errorf("reg address out of range (0-0xFFFF): 0x%X", op.Reg)
	}
	// Val and mask must have same byte length if mask != 0
	if op.Mask != 0 {
		valBytes := byteLen(op.Val)
		maskBytes := byteLen(op.Mask)
		if valBytes != maskBytes {
			return fmt.Errorf("val (%d bytes) and mask (%d bytes) length mismatch", valBytes, maskBytes)
		}
	}
	return nil
}

//! byteLen returns the number of bytes needed to represent an integer.
func byteLen(v int) int {
	switch {
	case v <= 0xFF:
		return 1
	case v <= 0xFFFF:
		return 2
	default:
		return 4 // not used for typical I2C, but for safety
	}
}

//! openI2C opens the I2C bus device.
func openI2C(bus string) error {
	fd, err := syscall.Open(bus, syscall.O_RDWR, 0)
	if err != nil {
		return fmt.Errorf("failed to open %s: %v", bus, err)
	}
	i2cFd = fd
	return nil
}

//! closeI2C closes the I2C bus file descriptor.
func closeI2C() {
	if i2cFd != 0 {
		syscall.Close(i2cFd)
	}
}

//! i2cTransfer performs an I2C transfer using the I2C_RDWR ioctl.
//! @param addr 7-bit device address.
//! @param writeBuf bytes to write (can be nil).
//! @param readLen number of bytes to read (0 if no read).
//! @return read data (if any) and error.
func i2cTransfer(addr uint16, writeBuf []byte, readLen int) ([]byte, error) {
	var msgs []i2c_msg
	// Write message (if any)
	if len(writeBuf) > 0 {
		msgs = append(msgs, i2c_msg{
			addr:  addr,
			flags: 0,
			len:   uint16(len(writeBuf)),
			buf:   uintptr(unsafe.Pointer(&writeBuf[0])),
		})
	}
	// Read message (if needed)
	var readBuf []byte
	if readLen > 0 {
		readBuf = make([]byte, readLen)
		msgs = append(msgs, i2c_msg{
			addr:  addr,
			flags: I2C_M_RD,
			len:   uint16(readLen),
			buf:   uintptr(unsafe.Pointer(&readBuf[0])),
		})
	}
	if len(msgs) == 0 {
		return nil, nil
	}
	data := i2c_rdwr_ioctl_data{
		msgs:  uintptr(unsafe.Pointer(&msgs[0])),
		nmsgs: uint32(len(msgs)),
	}
	_, _, errno := syscall.Syscall(syscall.SYS_IOCTL, uintptr(i2cFd), I2C_RDWR, uintptr(unsafe.Pointer(&data)))
	if errno != 0 {
		return nil, fmt.Errorf("I2C_RDWR ioctl failed: %v", errno)
	}
	return readBuf, nil
}

//! writeReg writes data to a register.
//! @param addr 7-bit device address.
//! @param reg register address (8 or 16 bits).
//! @param data data bytes to write.
func writeReg(addr uint16, reg int, data []byte) error {
	// Build register address bytes
	var regBytes []byte
	if reg <= 0xFF {
		regBytes = []byte{byte(reg)}
	} else {
		regBytes = []byte{byte(reg >> 8), byte(reg & 0xFF)}
	}
	// Combine register address and data
	buf := append(regBytes, data...)
	_, err := i2cTransfer(addr, buf, 0)
	return err
}

//! readReg reads data from a register.
//! @param addr 7-bit device address.
//! @param reg register address (8 or 16 bits).
//! @param len number of bytes to read.
//! @return read data.
func readReg(addr uint16, reg int, len int) ([]byte, error) {
	var regBytes []byte
	if reg <= 0xFF {
		regBytes = []byte{byte(reg)}
	} else {
		regBytes = []byte{byte(reg >> 8), byte(reg & 0xFF)}
	}
	return i2cTransfer(addr, regBytes, len)
}

//! intFromBytes converts a byte slice to an integer (big-endian).
func intFromBytes(b []byte) int {
	var v int
	for _, c := range b {
		v = (v << 8) | int(c)
	}
	return v
}

//! bytesFromInt converts an integer to a byte slice of given length (big-endian).
func bytesFromInt(v int, nbytes int) []byte {
	b := make([]byte, nbytes)
	for i := nbytes - 1; i >= 0; i-- {
		b[i] = byte(v & 0xFF)
		v >>= 8
	}
	return b
}

//! executeOperation performs one I2C operation with detailed logging.
func executeOperation(op Operation, verbose bool) error {
	totalOps++
	addr := uint16(op.Dev)
	reg := op.Reg
	val := op.Val
	mask := op.Mask

	fmt.Printf("\n[%d] %s: dev=0x%02X, reg=0x%X, val=0x%X, mask=0x%X\n",
		totalOps, op.Type, addr, reg, val, mask)

	if op.Type == "w" {
		// Write operation (may be masked)
		dataBytes := byteLen(val)
		if dataBytes == 0 {
			return fmt.Errorf("invalid val: 0x%X", val)
		}
		if mask != 0 {
			// Read current value first (read-modify-write)
			fmt.Printf("  -> Masked write: reading current %d-byte register value...\n", dataBytes)
			curBytes, err := readReg(addr, reg, dataBytes)
			if err != nil {
				failOps++
				return fmt.Errorf("failed to read current value: %v", err)
			}
			curVal := intFromBytes(curBytes)
			fmt.Printf("  -> Current value: 0x%0*X\n", dataBytes*2, curVal)
			// Apply mask
			newVal := (curVal & ^mask) | (val & mask)
			fmt.Printf("  -> New value after mask: 0x%0*X\n", dataBytes*2, newVal)
			val = newVal
		}
		// Write the final value
		data := bytesFromInt(val, byteLen(val))
		fmt.Printf("  -> Writing data: %X\n", data)
		if err := writeReg(addr, reg, data); err != nil {
			failOps++
			return fmt.Errorf("write failed: %v", err)
		}
		successOps++
		fmt.Printf("  -> Write successful.\n")
	} else if op.Type == "r" {
		// Read operation
		dataBytes := byteLen(val) // val determines expected read length
		if dataBytes == 0 {
			return fmt.Errorf("invalid val: 0x%X", val)
		}
		fmt.Printf("  -> Reading %d bytes from register...\n", dataBytes)
		readBytes, err := readReg(addr, reg, dataBytes)
		if err != nil {
			failOps++
			return fmt.Errorf("read failed: %v", err)
		}
		readVal := intFromBytes(readBytes)
		fmt.Printf("  -> Read value: 0x%0*X\n", dataBytes*2, readVal)
		if mask != 0 {
			maskedRead := readVal & mask
			expectedMasked := val & mask
			fmt.Printf("  -> Masked read (mask=0x%0*X): 0x%0*X\n", dataBytes*2, mask, dataBytes*2, maskedRead)
			fmt.Printf("  -> Expected masked value: 0x%0*X\n", dataBytes*2, expectedMasked)
			if maskedRead == expectedMasked {
				fmt.Printf("  -> Comparison: PASS\n")
			} else {
				fmt.Printf("  -> Comparison: FAIL (0x%0*X != 0x%0*X)\n", dataBytes*2, maskedRead, dataBytes*2, expectedMasked)
				failOps++
				return fmt.Errorf("read value mismatch")
			}
		} else {
			fmt.Printf("  -> No mask, no comparison.\n")
		}
		successOps++
	}
	return nil
}

//! printStats prints final statistics.
func printStats() {
	fmt.Printf("\n========== STATISTICS ==========\n")
	fmt.Printf("Total operations: %d\n", totalOps)
	fmt.Printf("Successful:       %d\n", successOps)
	fmt.Printf("Failed:           %d\n", failOps)
	if totalOps > 0 {
		fmt.Printf("Success rate:     %.1f%%\n", float64(successOps)/float64(totalOps)*100)
	}
	fmt.Printf("================================\n")
}

//! main entry point.
func main() {
	var configFile string
	var useDefault bool

	flag.StringVar(&configFile, "f", "", "Path to TOML configuration file")
	flag.BoolVar(&useDefault, "c", false, "Use default config file './i2czero.toml'")
	flag.Parse()

	if configFile == "" && useDefault {
		configFile = "i2czero.toml"
	}
	if configFile == "" {
		fmt.Fprintf(os.Stderr, "Usage: %s [-c] | -f <config.toml>\n", os.Args[0])
		fmt.Fprintf(os.Stderr, "  -c            Use default config file './i2czero.toml'\n")
		fmt.Fprintf(os.Stderr, "  -f <file>     Use specified TOML file\n")
		os.Exit(1)
	}

	// Parse TOML
	var conf Config
	_, err := toml.DecodeFile(configFile, &conf)
	if err != nil {
		log.Fatalf("Failed to parse TOML file: %v", err)
	}

	// Validate configuration
	if conf.Bus == "" {
		conf.Bus = "/dev/i2c-1" // default bus
	}
	if conf.DelayMs < 0 {
		conf.DelayMs = 0
	}
	if len(conf.Ops) == 0 {
		log.Fatalf("No operations defined in config file")
	}
	for i, op := range conf.Ops {
		if err := validateOperation(&op); err != nil {
			log.Fatalf("Operation %d invalid: %v", i+1, err)
		}
	}

	// Open I2C bus
	if err := openI2C(conf.Bus); err != nil {
		log.Fatalf("Failed to open I2C bus %s: %v", conf.Bus, err)
	}
	defer closeI2C()

	fmt.Printf("I2C tool started. Bus: %s\n", conf.Bus)
	fmt.Printf("Delay between operations: %d ms\n\n", conf.DelayMs)

	// Execute operations
	for i, op := range conf.Ops {
		if err := executeOperation(op, true); err != nil {
			fmt.Printf("Operation %d failed: %v\n", i+1, err)
		}
		if i < len(conf.Ops)-1 && conf.DelayMs > 0 {
			time.Sleep(time.Duration(conf.DelayMs) * time.Millisecond)
		}
	}

	printStats()
}
