@{
from xml.sax.saxutils import escape, quoteattr

# XML parsers turn a literal carriage return into a newline.
text_entities = {'\r': '&#13;'}
}@
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format@(package_format).xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="@package_format">
  <name>@package_name</name>
  <version>0.0.0</version>
  <description>@(escape(package_description, text_entities))</description>
  <maintainer email=@(quoteattr(maintainer_email))>@(escape(maintainer_name, text_entities))</maintainer>
  <license>@(escape(package_license, text_entities))</license>

@[if buildtool_dependencies]@
@[  for dep in buildtool_dependencies]@
  <buildtool_depend>@dep</buildtool_depend>
@[  end for]@

@[end if]@
@[if dependencies]@
@[  for dep in dependencies]@
  <depend>@dep</depend>
@[  end for]@

@[end if]@
@[if test_dependencies]@
@[  for dep in test_dependencies]@
  <test_depend>@dep</test_depend>
@[  end for]@

@[end if]@
  <export>
@[if exports]@
@[  for export in exports]@
    <@export.tagname>@export.content</@export.tagname>
@[  end for]@
@[end if]@
  </export>
</package>
