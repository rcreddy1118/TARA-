
#!/usr/bin/env python3

import csv
import sys


def main():
    if len(sys.argv) != 2:
        sys.exit("Usage: python G16_csv_to_banks.py memory_dump.csv")

    filename = sys.argv[1]
    memory = {}

    # Read the TARA Studio CSV.
    with open(filename, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)

        # Expected columns: address, hex, decimal
        if not reader.fieldnames or not {
            "address", "hex"
        }.issubset({name.strip().lower() for name in reader.fieldnames}):
            sys.exit("CSV must contain address, hex, and decimal columns.")

        # Normalize column names, ignoring capitalization and spaces.
        reader.fieldnames = [
            name.strip().lower() for name in reader.fieldnames
        ]

        for row in reader:
            address = int(row["address"].strip(), 0)
            value = int(row["hex"].strip().removeprefix("0x"), 16)

            if address < 0:
                sys.exit(f"Invalid address: {address}")

            if not 0 <= value <= 255:
                sys.exit(
                    f"Value out of byte range at address {address}: {value}"
                )

            memory[address] = value

    if not memory:
        sys.exit("No memory data found.")

    # Fill missing addresses with zero.
    size = max(memory) + 1
    if size % 2:
        size += 1

    # Split bytes by address parity.
    even = [memory.get(i, 0) for i in range(0, size, 2)]
    odd = [memory.get(i, 0) for i in range(1, size, 2)]

    # Write Logisim-compatible raw hexadecimal files.
    for filename, bank in [
        ("G16_even_bank.hex", even),
        ("G16_odd_bank.hex", odd),
    ]:
        with open(filename, "w", encoding="utf-8") as f:
            f.write("v2.0 raw\n")

            for i in range(0, len(bank), 16):
                f.write(
                    " ".join(f"{byte:02x}" for byte in bank[i:i + 16])
                    + "\n"
                )

    print(f"Loaded {len(memory)} CSV entries.")
    print(f"Memory range: 0x0000 to 0x{size - 1:04X}")
    print("First bytes:",
          " ".join(f"{memory.get(i, 0):02X}" for i in range(min(size, 8))))
    print("Created G16_even_bank.hex and G16_odd_bank.hex")


if __name__ == "__main__":
    main()
