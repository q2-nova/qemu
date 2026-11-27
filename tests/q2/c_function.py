"""Extract a C function for direct host-side model controls."""
import re

def function(text,name):
 pattern=r'^(?:static\s+)?[A-Za-z_][\w *]*\b'+re.escape(name)+r'\('
 candidates=list(re.finditer(pattern,text,re.M));start=brace=None
 for match in candidates:
  opening=text.index('{',match.end())
  if ';' not in text[match.end():opening]:
   start,brace=match.start(),opening
   break
 if start is None:raise ValueError('C function definition missing: '+name)
 level=1;end=brace+1
 while level:
  level+=(text[end]=='{')-(text[end]=='}');end+=1
 return text[start:end]
