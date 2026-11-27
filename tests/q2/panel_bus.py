"""Bare-board I2C writes used by the touchscreen qtests."""

GPIO_C = 0x10010200
I2C3 = 0x10053000


def set_panel_supply(write, on):
    def pin(bit, high):
        write(GPIO_C + (0x44 if high else 0x48), bit)

    scl, sda = 1 << 23, 1 << 24
    for register in (0x18, 0x24, 0x38):
        write(GPIO_C + register, scl | sda)
    pin(sda, True)
    pin(scl, True)
    pin(sda, False)  # START
    pin(scl, False)
    for byte in (0x34 << 1, 0x90, 1 << 2 if on else 0):
        for bit in range(7, -1, -1):
            pin(sda, bool(byte & (1 << bit)))
            pin(scl, True)
            pin(scl, False)
        pin(sda, True)  # Release SDA for the model's ACK.
        pin(scl, True)
        pin(scl, False)
    pin(sda, False)
    pin(scl, True)
    pin(sda, True)  # STOP


def set_panel_normal(write, step):
    write(I2C3 + 0x6c, 0)
    write(I2C3 + 4, 0x15)
    write(I2C3 + 0x6c, 1)
    write(I2C3 + 0x10, 0xe5)
    write(I2C3 + 0x10, 0x200)
    step(1_000_000)
