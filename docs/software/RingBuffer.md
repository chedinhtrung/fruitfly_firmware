## The Ring Buffer

The ring buffer follows the classic design of a ring buffer on https://en.wikipedia.org/wiki/Circular_buffer. 

But with a very important thread / interrupt safety feature! In short, incrementing the tail and reading out the content at the tail can happen in reverse order, scrambled by the compiler. The process is so hard to put into words that it is best explained in this doc here: 

https://app.notion.com/p/Random-crap-1f537ebae43180dfa0daee128debbb91?p=40c37ebae431805c9bafc21934617807&pm=s

Which also explains the fix.