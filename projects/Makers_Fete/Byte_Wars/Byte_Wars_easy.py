# Byte Wars - Decoding Challange - Easy

vow = ["A","E","I","O","U","a","e","i","o","u"]


while 1:
    msg = input("Enter a message : ")
    out = ""
    num = 0
    
    for char in msg:    
        if char.isdigit():
            num += int(char)
        elif char.isspace():
            out += "-"
        elif char.isalpha():
            if char in vow:
                out += char.title()
            else:
                out += char.lower()
        else:
            out += char
    if num != 0:
        out = str(num) + out
    
    if len(msg)>15:
        print("message is too long!")
    elif len(msg)<5:
        print("message is too short!")
    else:
        print(out)