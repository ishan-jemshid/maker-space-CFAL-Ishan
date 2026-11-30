"""Byte Wars decoding logic (server-side only - never sent to the browser).

This is a line-for-line port of the original JavaScript so that every
output matches exactly. Notes on matching JS behaviour:
  * JS /[0-9]/ and /[a-zA-Z]/ only match ASCII, so we use explicit ASCII sets
    (str.isdigit()/isalpha() would also accept non-ASCII characters).
  * JS msg.length counts UTF-16 code units, so the Easy length check does too.
"""

VOW = ["a", "e", "i", "o", "u", "A", "E", "I", "O", "U"]
DIGITS = "0123456789"
LETTERS = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"


def _js_length(s):
    """Length of a string as JavaScript's String.length would report it."""
    return len(s.encode("utf-16-le", "surrogatepass")) // 2


# --- MEDIUM LOGIC ---
def digit_sum(a, b):
    c = a + b
    return c - 9 if c > 9 else c


def binary(x):
    if x > 0:
        bin_str = ""
        while x != 0:
            bin_str = str(x % 2) + bin_str
            x = x // 2
        return bin_str
    return ""


def decode_medium(msg):
    out = ""
    last_char = ""
    dig_sum = 0
    no_vow = 0
    no_spcs = 0

    for char in msg:
        if char in DIGITS:
            dig_sum = digit_sum(int(char), dig_sum)

        if (char in LETTERS or char == " ") and last_char != "" and last_char in DIGITS:
            out += str(dig_sum)
            dig_sum = 0

        if char in LETTERS:
            if char in VOW:
                out += "*"
                no_vow += 1
            elif char == char.lower():
                out += char.upper()
            else:
                out += char.lower()

        if char == " ":
            out += "-"
            no_spcs += 1

        last_char = char

    if dig_sum != 0:
        out += str(dig_sum)

    out += "[" * no_spcs
    out += binary(no_vow)
    out += "]" * no_spcs

    return out


# --- EASY LOGIC ---
def decode_easy(msg):
    if _js_length(msg) > 10:
        return "message is too long!"
    if _js_length(msg) < 4:
        return "message is too short!"

    out = ""
    num = 1

    for char in msg:
        if char in DIGITS:
            num *= int(char)
        elif char == " ":
            out += "-"
        elif char in LETTERS:
            if char in VOW:
                out += char.upper()
            else:
                out += char.lower()
        else:
            out += char

    return str(num) + out
