"""CPU yuk ureteci: tek cekirdegi mesgul eden sonsuz dongu (islem yuku enjeksiyonu icin)."""
import sys
import time


def main():
    duty = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    x = 0
    while True:
        end = time.perf_counter() + 0.01 * duty
        while time.perf_counter() < end:
            x += 1
        if duty < 1.0:
            time.sleep(0.01 * (1.0 - duty))


if __name__ == '__main__':
    main()
