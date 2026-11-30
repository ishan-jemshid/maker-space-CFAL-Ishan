# Byte Wars - decoding challange - Medium

def digit_sum(a,b):
    c = a + b
    if c > 9:
        c = c - 9
    return c

def binary(x):
    if x > 0:
        binary = ""
        while x != 0:
            binary = str(x % 2) + binary
            x //= 2
        return binary
    else:
        return ""

while 1:
    msg = input("Enter a message : ")
    out = ""
    last_char = ""
    dig_sum = 0
    vow = ["a","e","i","o","u","A","E","I","O","U"]
    no_vow = 0 # vowels
    no_spcs = 0 #spaces

    #Traversing the main string
    for char in msg:

        # Sum of digits part
        if char.isdigit():
            dig_sum = digit_sum(int(char),dig_sum)
        
        if (char.isalpha() or char.isspace()) and last_char.isdigit():
            out += str(dig_sum)
            dig_sum = 0

        # Charachter part
        if char.isalpha():
            if char in vow:
                out += "*"
                no_vow += 1
            elif char.istitle():
                out += char.lower()
            else:
                out += char.title()

        #Spaces
        if char.isspace():
            out += "-"
            no_spcs += 1
        
        #Info on last character
        last_char = char

    #If dig_sum isnt printed out yet
    if dig_sum != 0:
        out += str(dig_sum)
    
    #No:Spaces as brackets
    out += "[" * no_spcs

    #No:vowels in binary + bracket close
    out += (binary(no_vow))

    out += "]" * no_spcs
    
    print(out)
