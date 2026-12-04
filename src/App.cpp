#include <afxwin.h>
#include <afxcmn.h>
#include "MainFrame.h"

class CMYcadApp : public CWinApp {
public:
 BOOL InitInstance() override {
  INITCOMMONCONTROLSEX controls{sizeof(INITCOMMONCONTROLSEX),ICC_WIN95_CLASSES|ICC_TREEVIEW_CLASSES|ICC_LISTVIEW_CLASSES};
  InitCommonControlsEx(&controls);
  CWinApp::InitInstance();
  AfxEnableControlContainer();
  auto* frame=new CMainFrame();
  if(!frame->GetSafeHwnd()){delete frame;return FALSE;}
  m_pMainWnd=frame;
  frame->ShowWindow(SW_SHOW);
  frame->UpdateWindow();
  return TRUE;
 }
};
CMYcadApp theApp;
