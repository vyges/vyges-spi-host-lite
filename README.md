# vyges-spi-host-lite

Lightweight SPI master controller with native TL-UL slave interface. Vyges original IP — no OpenTitan RACL/lifecycle dependencies.

## Features

- SPI modes 0–3 (CPOL/CPHA configurable via register)
- Configurable clock divider: SCLK = clk_i / (2 * (div+1))
- 8/16/32-bit transfer length
- TX and RX FIFOs (configurable depth, default 8)
- Single chip-select output (software-controlled)
- Interrupts: tx_empty, rx_full, idle

## Register Map

| Offset | Name    | Access | Description |
|--------|---------|--------|-------------|
| 0x00   | CTRL    | RW     | [0] enable, [1] cpol, [2] cpha, [4:3] xfer_len (0=8,1=16,2=32), [5] loopback: receive MOSI instead of the MISO pin, for a self-test |
| 0x04   | STATUS  | RO     | [0] busy, [1] tx_full, [2] tx_empty, [3] rx_full, [4] rx_empty |
| 0x08   | DIV     | RW     | [15:0] clock divider value |
| 0x0C   | TXDATA  | WO     | Write to push TX FIFO |
| 0x10   | RXDATA  | RO     | Read to pop RX FIFO |
| 0x14   | CSCTRL  | RW     | [0] cs_assert (1 = drive CS low) |
| 0x18   | INTR_EN | RW     | [0] tx_empty_en, [1] rx_full_en, [2] idle_en |
| 0x1C   | INTR_ST | RW     | Write-1-to-clear interrupt status |

Each word uses the CTRL and DIV settings in force when it loads from the TX FIFO. A write to CTRL or DIV during a transfer applies from the next word.

- `busy` is 1 from the write that puts a word into the TX FIFO until the last bit of the last word is out, without a gap between words. While the host is disabled, waiting words do not count as busy.
  A driver selects the device with CSCTRL, writes its words, waits until `busy` is 0, and releases the device.
- The idle interrupt is set when `busy` falls: once per burst, after the last word.
- The tx_empty and rx_full interrupts follow a condition: cleared while the TX FIFO is still empty, or the RX FIFO still full, they are set again at once. Fill or read the FIFO first, or disable the interrupt.
- Every word sent also puts one received word into the RX FIFO. A write to TXDATA while `tx_full` is 1 is ignored, and a word received while `rx_full` is 1 is lost: read RXDATA as many times as words
  were written, at least every FIFO_DEPTH words.
- MISO is sampled at the clock edge at which SCLK moves to its sampling edge: the device's data must be stable at the input (div+1) clock periods after the edge that launches it, minus the setup time. Pads and
  synchronizers in the path count.

## Parameters

| Parameter  | Default | Description |
|------------|---------|-------------|
| FIFO_DEPTH | 8       | TX and RX FIFO depth (entries) |

## Usage

Direct TL-UL crossbar connection — no bridge IP needed.

```yaml
# soc-spec.yaml
peripherals:
  - ip: vyges-spi-host-lite
    instance: u_spi
    base_address: '0x40200000'
    size: 4KB
```

## Target Application

ADXL355 MEMS accelerometer for vibration monitoring / predictive maintenance edge sensor SoC.

## License

Apache-2.0 — see [LICENSE](LICENSE).
