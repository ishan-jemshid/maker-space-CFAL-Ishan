num_emails = int(input("Enter No: Emails : "))
email = ()
name = ()
domain = ()
for i in range (0,num_emails):
    mail = str(input("Enter Email No: "+str(i+1)+" : "))
    email += (mail,)
    name += (mail.split("@")[0],)
    domain += (mail.split("@")[1],)

print(email)
print(name)
print(domain)