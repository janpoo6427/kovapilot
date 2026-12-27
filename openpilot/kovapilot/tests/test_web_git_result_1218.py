import pytest

from .test_kovaweb_git_watch_1216 import NODE, run
from .test_kovaweb_register_1216 import _page

pytestmark = pytest.mark.skipif(NODE is None, reason="node is not installed")


def test_lost_post_response_only_reads_even_on_second_click(tmp_path):
  out = run(tmp_path, '''
  gitPrepare(); gitPrepare(); await flush();
  calls[0].reject(new TypeError('network')); await flush();
  out.unknown = said.at(-1)[0]; gitPrepare(); await flush();
  fire(); await flush(); calls[1].reject(new TypeError('offline')); await flush();
  fire(); await flush(); calls[2].resolve(doc('ready')); await flush();
  out.paths = paths(); out.drawn = drawn; out.timers = timers.size; out.last = said.at(-1)[0];
  ''')
  assert out['paths'] == ['/api/git/prepare', '/api/git', '/api/git']
  assert '미확인' in out['unknown'] and out['last'] == '' and out['drawn'] == ['ready'] and not out['timers']


def test_immediate_failure_not_reported_as_success(tmp_path):
  out = run(tmp_path, '''
  gitPrepare(); await flush(); calls[0].resolve(doc('failed')); await flush();
  out.kinds = said.map(x => x[1]); out.drawn = drawn;
  ''')
  assert out['drawn'] == ['failed'] and 'success' not in out['kinds']


def test_expiry_stays_unknown_until_read_on_return(tmp_path):
  out = run(tmp_path, '''
  watchGit(doc('preparing')); gitWatch.until = 0; fire(); await flush(); out.notice = said.at(-1)[0];
  gitBack(); await flush(); calls[0].resolve(doc('failed')); await flush(); out.drawn = drawn; out.paths = paths();
  ''')
  assert '미확인' in out['notice'] and out['drawn'] == ['failed'] and out['paths'] == ['/api/git']


def test_first_session_read_can_recover_without_pairing_or_post(tmp_path):
  out = _page(tmp_path, """
  kw.session = null; calls.length = 0;
  const original = fetch;
  fetch = async () => { throw new TypeError('offline'); };
  await connectPage(); out.offline = document.getElementById('kw-message').textContent;
  fetch = original; await Promise.all([connectPage(), connectPage()]);
  out.calls = calls; out.visible = shown('kw-settings');
  """)
  assert '콤마 주소' in out['offline'] and out['visible']
  assert out['calls'] == ['GET /api/session', 'GET /api/settings']
