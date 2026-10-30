"""Keep bulk fixture transfer ahead of any browser control document."""
from pathlib import Path
import re,unittest

ROOT=Path(__file__).resolve().parent

def validate_setup(source,projected=False):
    preload=source.index('await page.addInitScript(')
    navigation=source.index('await page.goto(url)')
    readiness=source.index('await page.waitForFunction(')
    consume=source.index('const course',readiness)
    if not preload<navigation<readiness<consume:
        raise ValueError('bulk course must precede control document')
    if 'globalThis.qualificationCourse' not in source[consume:consume+80]:
        raise ValueError('consume exact preinstalled course')
    if re.search(r'page\.evaluate\((?:async\s*)?course\s*=>',source) or re.search(r'},\s*course\);',source):
        raise ValueError('live bulk course argument')
    expression='{...projectPageCourse(course), periodic_source: course.periodic_source}' if projected else 'course'
    if "Object.defineProperty(globalThis,'qualificationCourse',{value:${JSON.stringify("+expression+")}})" not in source:
        raise ValueError('exact generated source required')

class BrowserCourseSetup(unittest.TestCase):
    def test_current_fixtures_preinstall_before_navigation(self):
        for name in ('qualification_browser.mjs','g4_browser.mjs'):
            with self.subTest(name=name):validate_setup((ROOT/name).read_text(),projected=name=='g4_browser.mjs')
    def test_projected_course_requires_periodic_source(self):
        source=(ROOT/'g4_browser.mjs').read_text()
        with self.assertRaisesRegex(ValueError,'exact generated source'):
            validate_setup(source.replace(', periodic_source: course.periodic_source',''),projected=True)
    def test_late_preload_is_rejected(self):
        source=(ROOT/'qualification_browser.mjs').read_text()
        start=source.index(' await page.addInitScript(');end=source.index('\n',start)
        preload=source[start:end];source=source[:start]+source[end:]
        position=source.index('await page.goto(url);')+len('await page.goto(url);')
        with self.assertRaisesRegex(ValueError,'precede'):
            validate_setup(source[:position]+'\n'+preload+source[position:])
    def test_live_bulk_transfer_is_rejected(self):
        source=(ROOT/'g4_browser.mjs').read_text()
        with self.assertRaisesRegex(ValueError,'live bulk'):
            validate_setup(source+'\nawait page.evaluate(course => course, course);')
    def test_missing_or_changed_course_binding_is_rejected(self):
        source=(ROOT/'qualification_browser.mjs').read_text()
        with self.assertRaisesRegex(ValueError,'exact preinstalled'):
            validate_setup(source.replace('const course=globalThis.qualificationCourse','const course={}'))

if __name__=='__main__':unittest.main()
